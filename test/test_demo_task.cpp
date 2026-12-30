#include "demo_1f/tasks/task_manager.hpp"
#include "demo_1f/tasks/recovery/demo_recovery.hpp"
#include "demo_1f/motions/handover/cup_handover_motion.hpp"
#include <algorithm>
#include <functional>
#include <gtest/gtest.h>
#include <stdexcept>
#include <thread>

using namespace std::chrono_literals;
namespace demo_1f {
// Replay transport responses without exposing execution controls on TaskManager.
class TaskManagerTestAccess {
public:
  using Request = DemoRunner::PickRequest;
  static void remove_side(TaskManager & manager) { manager.side_.port_ = nullptr; }
  static bool waits_for_side(const std::string & name) {
    for (const auto stage : kStages) {
      if (to_string(stage) == name) return DemoRunner::waits_for_side(stage);
    }
    ADD_FAILURE() << "No stage named " << name;
    return false;
  }
  static Request current(const TaskManager & manager) { return manager.demo_->pick(); }
  static std::uint64_t run(const TaskManager & manager) { return manager.demo_->demo_run_id_; }
  static std::string detail(const TaskManager & manager) { return manager.demo_->demo_detail_; }
  static std::string stage(const TaskManager & manager) { return to_string(manager.demo_->run_.stage); }
  static void tick_demo(TaskManager & manager) { manager.demo_->tick_demo(); }
  static void tick(TaskManager & manager) { manager.tick(); }
  static msg::DemoStatus progress(const TaskManager & manager) {
    msg::DemoStatus status;
    status.task_state = manager.context_.snapshot().task_state;
    manager.demo_->describe_progress(status);
    return status;
  }
  static double side_seconds(const TaskManager & manager) { return manager.side_.right_seconds; }
  static double left_seconds(const TaskManager & manager) { return manager.side_.left_seconds; }
  static std::optional<GraspState> grasp(const TaskManager & manager) { return manager.demo_->grasp_->last(); }
  static bool side_failed(const TaskManager & manager) { return manager.side_.failure.has_value(); }
  static void start_right_return(TaskManager & manager, const std::string & last_left_sequence) {
    manager.side_.left_sequence_ = last_left_sequence; // What an earlier demo left behind.
    std::string reason;
    EXPECT_TRUE(manager.side_.start(reason)) << reason;
  }
  // Only the test ticks from now on: tick_demo() alone, without the 200 ms status of tick().
  static void stop_timer(TaskManager & manager) { manager.timer_->cancel(); }
  static void published(TaskManager & manager, std::chrono::milliseconds ago) {
    manager.last_publish_ = Clock::now() - ago;
  }
  // Cup recovery: the left arm has arrived and a new cup estimate is awaited.
  static bool cup_waiting(const TaskManager & manager) {
    const auto * recovery = std::get_if<DemoRunner::CupRecovery>(&manager.demo_->progress_);
    return recovery && recovery->arrived.has_value();
  }
  // The same entry points the pick action and release callbacks call.
  static void feedback(TaskManager & manager, const Request & request,
      ffw_vision_msgs::action::PickDynamixel::Feedback::ConstSharedPtr feedback) {
    manager.demo_->pick_client_->on_feedback(request, feedback);
  }
  static void goal_response(TaskManager & manager, const Request & request,
      PickClient::Handle::SharedPtr handle) {
    manager.demo_->pick_client_->on_goal_response(request, handle);
  }
  static void result(TaskManager & manager, const Request & request,
      const rclcpp_action::ClientGoalHandle<ffw_vision_msgs::action::PickDynamixel>::WrappedResult & result) {
    manager.demo_->pick_client_->on_result(request, result);
  }
  static void latch(TaskManager & manager, const std::string & code, const std::string & detail) {
    manager.fault_.latch(code, detail);
  }
  static void release(TaskManager & manager, const Request & request,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
    manager.demo_->pick_client_->on_release_response(request, response);
  }
};

namespace {
using Demo = action::RunDemo;
using Pick = ffw_vision_msgs::action::PickDynamixel;

class Environment : public ::testing::Environment {
  void SetUp() override { int argc = 0; rclcpp::init(argc, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};
auto * environment = ::testing::AddGlobalTestEnvironment(new Environment);

class Executor : public ExecutorPort {
public:
  std::vector<std::string> executed;
  ExecutionResult state;
  std::string rejected_step;
  bool stall = false;
  bool cancel_stalls = false; // Cancel leaves a running motion stopping until the test ends it.
  std::function<void()> on_tick;
  bool ready(const MotionSequence &, std::string &) const override { return true; }
  bool start(const Step & step) override {
    executed.push_back(step.name);
    if (step.name == rejected_step) {
      state = {ExecutionState::Failed, "EXECUTION_FAILED", "test execution failure"};
      return false;
    }
    state.state = ExecutionState::Running;
    return true;
  }
  void tick() override {
    if (on_tick) on_tick();
    if (!stall && state.state == ExecutionState::Running)
      state.state = ExecutionState::Succeeded;
  }
  void cancel(const std::string & code, const std::string & detail) override {
    if (cancel_stalls) { // As cancel_main(): only a running motion takes the stop request.
      if (state.state == ExecutionState::Running) state.state = ExecutionState::Cancelling;
      return;
    }
    state = {ExecutionState::Cancelled, code, detail};
  }
  ExecutionResult result() const override { return state; }
  std::vector<std::vector<std::string>> prepared; // Step names of each prepare_sequence().
  std::vector<std::map<std::string, double>> prepared_starts;
  int discards = 0;
  bool prepare_sequence(const std::vector<Step> & steps,
      const std::map<std::string, double> & start) override {
    std::vector<std::string> names;
    for (const auto & step : steps) names.push_back(step.name);
    prepared.push_back(names);
    prepared_starts.push_back(start);
    return true;
  }
  void discard_prepared() override { ++discards; }
};
// Records head goals; a sent goal never reports completion, like a stalled controller.
class Head : public HeadCommandPort {
public:
  std::vector<std::string> commands; // Every send attempt, in order.
  int cancels = 0;
  bool refuse = false;    // Missing server or rejection: nothing sent.
  bool in_flight = false;
  bool command(const std::string & name) override {
    commands.push_back(name);
    in_flight = !refuse;
    return !refuse;
  }
  void cancel() override {
    ++cancels;
    in_flight = false;
  }
};
// Side return stand-in: finishes on its first tick unless stalled.
class Side : public SideMotionPort {
public:
  int starts = 0, cancels = 0;
  bool stall = false, refuse = false;
  bool stall_cup_back = false, cup_exit_passed = false, home = false;
  bool cancel_stalls = false; // Cancel leaves the stop unconfirmed until the test ends it.
  bool ignore_cancel = false; // The stop request has not reached the arm yet: still Running.
  // Left return (start_sequence): unsupported unless enabled, as the port default.
  bool left_supported = false, stall_left = false, refuse_left = false;
  std::string refuse_only; // This left sequence alone is refused before motion.
  int left_starts = 0;
  std::string active = "right";
  std::vector<std::string> order; // Sequence of every start, in order.
  std::vector<Step> releases;
  int discards = 0;
  ExecutionResult state;
  std::string sequence_arm(const std::string & sequence) const override {
    if (sequence.empty() || sequence == "cup_right_return" ||
        sequence == "handover_right_return" || sequence == "cup_back_right_return") return "right";
    return sequence == "left_return" || sequence == "place_left_return" ||
        sequence == kCupRecoverVia ? "left" : std::string();
  }
  bool start_sequence(const std::string & sequence, std::string & reason) override {
    if (sequence_arm(sequence) == "right") return start_right(sequence, reason);
    if (!left_supported) return SideMotionPort::start_sequence(sequence, reason);
    ++left_starts;
    active = "left";
    order.push_back(sequence);
    if (refuse_left || sequence == refuse_only) {
      reason = "test left refusal";
      state = {ExecutionState::Failed, "SIDE_NOT_READY", reason};
      state.retryable_before_motion = true;
      return false;
    }
    state = {ExecutionState::Running, {}, {}};
    return true;
  }
  std::string active_arm() const override { return active; }
  bool prepare_sequence(const std::string & sequence, const Step & release) override {
    if (sequence_arm(sequence).empty()) return false;
    releases.push_back(release);
    return true;
  }
  void discard_prepared() override { ++discards; }
  bool passed_step(const std::string & step) const override {
    return step == "cup_exit" && cup_exit_passed;
  }
  bool at_goal() const override { return home; }
  bool start(std::string & reason) override { return start_right("right_return", reason); }
  bool start_right(const std::string & sequence, std::string & reason) {
    ++starts;
    active = "right";
    order.push_back(sequence);
    if (refuse) {
      reason = "test side refusal";
      state = {ExecutionState::Failed, "PATH_PREPARATION_FAILED", reason};
      state.retryable_before_motion = true;
      return false;
    }
    state = {ExecutionState::Running, {}, {}};
    return true;
  }
  void tick() override {
    const bool pause_back = stall_cup_back && !order.empty() && order.back() == "cup_back_right_return";
    if (state.state == ExecutionState::Running && !pause_back &&
        !(active == "left" ? stall_left : stall)) {
      state.state = ExecutionState::Succeeded;
    }
  }
  void cancel() override {
    ++cancels;
    if (state.state == ExecutionState::Running && !ignore_cancel) {
      state = {cancel_stalls ? ExecutionState::Cancelling : ExecutionState::Cancelled,
          "CANCELLED", "test cancel"};
    }
  }
  ExecutionResult result() const override { return state; }
  std::string arm() const override { return "right"; }
  void fail(bool before_motion) {
    state = {ExecutionState::Failed, "EXECUTION_FAILED", "test side failure"};
    state.retryable_before_motion = before_motion;
  }
};
class Scene : public ApproachScenePort {
public:
  bool ready() const override { return true; }
  bool apply(const moveit_msgs::msg::PlanningScene & scene) override {
    applied.push_back(scene);
    return true;
  }
  ExecutionResult poll() override { return outcome; }
  std::vector<moveit_msgs::msg::PlanningScene> applied;
  ExecutionResult outcome{ExecutionState::Succeeded, {}, {}};
};
class Cup : public CupMotion {
public:
  using CupMotion::CupMotion;
  int runs = 0;
  int failures = 0;
  int first_failure = 1; // Runs first_failure .. first_failure + failures - 1 fail.
  std::string failure = "CUP_NOT_FOUND";
  std::string requested_arm;
  bool stall = false, refuse_ready = false, refuse_start = false;
  std::optional<TimePoint> cup_after; // Last require_cup_after() after a start.
  void require_cup_after(std::optional<TimePoint> after) override { cup_after = after; }
  bool is_ready_to_start(const std::string & arm, const std::string & cup_id,
      std::string & reason, bool execute = true) const override {
    if (refuse_ready) { reason = "Test readiness refusal"; return false; }
    return CupMotion::is_ready_to_start(arm, cup_id, reason, execute);
  }
  std::function<bool()> may_finish; // Unset: finishes on its first tick.
  std::string last_phase; // Entered one tick before finishing when set.
  bool start(const std::string & arm, const std::string & cup_id,
      std::string & reason, bool execute = true) override {
    requested_arm = arm;
    if (refuse_start) { reason = "Test start refusal"; return false; }
    return CupMotion::start(arm == "both" ? "left" : arm, cup_id, reason, execute);
  }
  std::string back_return;  // side_return_sequence(); empty as the port default.
  std::string side_return_sequence() const override { return back_return; }
  bool blocks = false; // Its scene or stop is unconfirmed.
  bool blocks_other_motion() const override { return blocks || CupMotion::blocks_other_motion(); }
  std::string target_frame; // Reports an approach target in this frame once ticked.
  void tick() override {
    if (!target_frame.empty()) approach_target_.header.frame_id = target_frame;
    if (result_.state == "CANCELLING") { result_.state = "CANCELLED"; return; }
    if (!running() || stall || (may_finish && !may_finish())) return;
    if (!last_phase.empty() && phase_ != last_phase) { phase(last_phase); return; }
    if (runs >= first_failure && runs < first_failure + failures) {
      fail(failure, "test failure");
      return;
    }
    result_.state = "SUCCEEDED";
    result_.sequence_completed = true;
  }
  // Demo blend hooks: handover side offers steps; pick side accepts and reports them.
  std::vector<Step> offered;
  bool blendable = false, blend_runs = true; // continue_into accepted / the path then ran.
  std::vector<std::string> received;
  std::string receiver;
  int after_insert = 0;
  std::vector<Step> continuous_steps(std::string & reason) const override {
    if (offered.empty()) reason = "test: nothing offered";
    return offered;
  }
  bool continue_into(std::vector<Step> steps, std::string hand) override {
    if (!blendable) return false;
    received.clear();
    for (const auto & step : steps) received.push_back(step.name);
    receiver = hand;
    return true;
  }
  bool continued_into_handover() const override { return blend_runs && !received.empty(); }
  void begin_after_insert() override { ++after_insert; }
protected:
  const char * initial_phase() const override { return "TEST_CUP"; }
  void reset() override { ++runs; }
};

class DemoTest : public ::testing::Test {
protected:
  rclcpp::Node::SharedPtr node;
  rclcpp::executors::SingleThreadedExecutor loop;
  rclcpp::Node::SharedPtr backend_node;
  rclcpp::executors::SingleThreadedExecutor backend_loop;
  bool separate_backend{false}, run_backend{true};
  Config config;
  ApproachConfig cup_config;
  Executor executor;
  Scene scene;
  std::unique_ptr<RobotContext> context;
  Head head;
  Side side;
  bool with_executor = true; // false: TaskManager gets no executor port.
  bool independent = true; // demo.independent_return
  bool blend = false;      // demo.blend_cup_lift_into_handover (+ its look_middle phase key)
  bool left_return = true;  // demo.left_return_after_refine
  std::string place_sequence; // approach.place_return_sequence
  std::unique_ptr<HandoverMotion> handover;
  std::unique_ptr<InitialPoseMotion> initial;
  std::unique_ptr<Cup> approach, refine, pick_cup, handover_cup, pour, handover_back, place;
  std::unique_ptr<TaskManager> manager;
  rclcpp_action::Server<Pick>::SharedPtr backend;
  rclcpp_action::Client<Demo>::SharedPtr client;
  std::shared_ptr<rclcpp_action::ServerGoalHandle<Pick>> pending_pick;
  int picks = 0, pick_failures = 0;
  int cells = 1, cell_picks = 0;   // Picks after the cells are gone report BASKET_EMPTY.
  int moved_failure_at = 0, stall_pick_at = 0;
  bool stall_pick = false, moved_failure = false, uncertain_stop = false;
  bool grasp_recover = false;      // demo.grasp_check.recover
  int plan_fails_after = 0;        // Picks after this many report PICK_PLAN_FAILED (0: none).
  std::vector<std::string> goals;  // "pick" or "recover", "+skip", "+keep" of every request.
  bool basket_seen = true;  // Wrist observer pose fed on every pump.
  double basket_age = 0;    // s
  int max_rounds = 0;       // 0 keeps the demo.max_cell_rounds default.
  bool prepare = false;     // demo.prepare_pick_during_refine; also serves /dynamixel_pick/release.
  double initial_target = .1; // Right arm initial pose target (pump reports 0).
  int cup_recoveries = -1;    // approach.cup_moved_recoveries; -1 keeps the default (2).
  double cup_timeout = 0;     // approach.cup_recover_timeout; 0 keeps the default (5 s).
  double retry_delay = .01;   // demo.retry_delay
  double pick_timeout = 0;    // demo.pick_timeout; 0 keeps the default (180 s).
  int cells_per_basket = 0;   // demo.cells_per_basket; 0 keeps the default (basket check).
  std::optional<geometry_msgs::msg::Point> cup_at; // Head BODY cup fed on every pump.
  bool manual_cancel = false, refuse_release = false;
  int early_picks = 0;      // Requests with hold_before_motion.
  int pumps = 0;
  std::vector<std::string> events; // Pick requests and releases in order.
  std::shared_ptr<rclcpp_action::ServerGoalHandle<Pick>> held_pick;
  std::shared_ptr<Pick::Result> held_result;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr release_service;
  bool defer_release_response{false};
  bool defer_release_processing{false};
  int releases_processed{0};
  std::shared_ptr<rmw_request_id_t> delayed_release_header;
  std_srvs::srv::Trigger::Response::SharedPtr delayed_release_response;
  std::vector<TaskManagerTestAccess::Request> observed_requests;
  std::vector<rclcpp_action::GoalUUID> accepted_pick_ids, cancelled_pick_ids;

  virtual CupMotion & handover_back_module() { return *handover_back; }

  void SetUp() override {
    std::vector<rclcpp::Parameter> overrides = {rclcpp::Parameter("demo.retry_delay", retry_delay),
        rclcpp::Parameter("demo.grasp_check.recover", grasp_recover),
        rclcpp::Parameter("demo.prepare_pick_during_refine", prepare),
        rclcpp::Parameter("demo.independent_return", independent),
        rclcpp::Parameter("demo.left_return_after_refine", left_return),
        rclcpp::Parameter("approach.place_return_sequence", place_sequence),
        rclcpp::Parameter("demo.head_poses.look_right",
            std::vector<std::string>{"PICK_DYNAMIXEL", "POUR_CUP", "/pour_cup",
                "PLACE_CUP/PLACE_RETREAT"}),
        rclcpp::Parameter("demo.head_poses.look_left",
            std::vector<std::string>{"APPROACH_CUP", "REFINE_CUP", "PICK_CUP", "PLACE_CUP",
                "/approach_cup", "/refine_cup", "/pick_cup", "/place_cup"})};
    if (max_rounds > 0) overrides.emplace_back("demo.max_cell_rounds", max_rounds);
    if (cup_recoveries >= 0) overrides.emplace_back("approach.cup_moved_recoveries", cup_recoveries);
    if (cup_timeout > 0) overrides.emplace_back("approach.cup_recover_timeout", cup_timeout);
    if (pick_timeout > 0) overrides.emplace_back("demo.pick_timeout", pick_timeout);
    if (cells_per_basket > 0) overrides.emplace_back("demo.cells_per_basket", cells_per_basket);
    if (blend) {
      overrides.emplace_back("demo.blend_cup_lift_into_handover", true);
      overrides.emplace_back("demo.head_poses.look_middle",
          std::vector<std::string>{"PICK_CUP/PICK_TO_HANDOVER"});
    }
    node = std::make_shared<rclcpp::Node>("demo_task_test",
        rclcpp::NodeOptions().parameter_overrides(overrides));
    config.require_tcp_tf = false;
    config.velocity_scale = config.acceleration_scale = .1;
    cup_config.travel_scale = cup_config.travel_acceleration = .2;
    cup_config.refine_speed = .06;
    cup_config.refine_acceleration = .015;
    cup_config.refine_correction_speed = .20;
    cup_config.refine_correction_acceleration = .12;
    cup_config.gripper_scale = cup_config.gripper_acceleration = .15;
    config.state_max_age = 5;
    for (const std::string name : {"left", "right"}) {
      ArmConfig arm;
      arm.name = name;
      arm.joints = {name + "_joint"};
      arm.gripper_joint = name + "_grip";
      config.arms[name] = arm;
    }
    MotionSequence sequence;
    sequence.direction = "right_to_left";
    sequence.giver = "right";
    sequence.receiver = "left";
    Step step;
    step.name = "handover_test";
    step.type = "joint";
    step.arm = "right";
    step.target = {initial_target};
    step.timeout = 1;
    step.duration = 1;
    sequence.steps = {step};
    config.motion_sequences[sequence.direction] = sequence;
    auto init = sequence;
    init.direction = "initial_pose";
    init.steps.front().name = "initial_test";
    config.motion_sequences[init.direction] = init;
    context = std::make_unique<RobotContext>(*node, config);
    handover = std::make_unique<HandoverMotion>(config, *context, executor);
    initial = std::make_unique<InitialPoseMotion>(config, *context, executor, &scene);
    approach = std::make_unique<Cup>(config, cup_config, *context, executor, scene);
    refine = std::make_unique<Cup>(config, cup_config, *context, executor, scene);
    pick_cup = std::make_unique<Cup>(config, cup_config, *context, executor, scene);
    handover_cup = std::make_unique<Cup>(config, cup_config, *context, executor, scene);
    pour = std::make_unique<Cup>(config, cup_config, *context, executor, scene);
    handover_back = std::make_unique<Cup>(config, cup_config, *context, executor, scene);
    place = std::make_unique<Cup>(config, cup_config, *context, executor, scene);
    manager = std::make_unique<TaskManager>(*node, *context, *handover,
        std::vector<CupMotionRegistration>{{"/approach_cup", *approach}, {"/refine_cup", *refine},
            {"/pick_cup", *pick_cup},
            {"/handover_cup", *handover_cup}, {"/pour_cup", *pour},
            {"/handover_cup_back", handover_back_module()}, {"/place_cup", *place}},
        initial.get(), &head, &side, with_executor ? &executor : nullptr);
    backend_node = separate_backend ? std::make_shared<rclcpp::Node>("fake_pick_backend") : node;
    if (separate_backend) backend_loop.add_node(backend_node);
    backend = rclcpp_action::create_server<Pick>(backend_node, "/dynamixel_pick/execute",
        [](const auto &, auto) { return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE; },
        [this](auto handle) {
          cancelled_pick_ids.push_back(handle->get_goal_id());
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](auto handle) {
          ++picks;
          observed_requests.push_back(TaskManagerTestAccess::current(*manager));
          accepted_pick_ids.push_back(handle->get_goal_id());
          EXPECT_FALSE(handle->get_goal()->move_to_observe);
          const bool hold = handle->get_goal()->hold_before_motion;
          goals.push_back(std::string(handle->get_goal()->recover ? "recover" : "pick") +
              (handle->get_goal()->skip_last ? "+skip" : "") +
              (handle->get_goal()->keep_skips ? "+keep" : ""));
          early_picks += hold;
          if (stall_pick || picks == stall_pick_at) { pending_pick = handle; return; }
          auto result = std::make_shared<Pick::Result>();
          result->holding = false; // No physical grasp verdict; motion success is sufficient.
          result->stop_confirmed = !uncertain_stop;
          if (picks <= pick_failures) {
            result->error_code = "OBJECT_NOT_FOUND";
            result->retryable = true;
            result->motion_started = moved_failure;
          } else if (plan_fails_after > 0 && picks > plan_fails_after) {
            result->error_code = "PICK_PLAN_FAILED"; // As ffw_pick with every object skipped.
            result->retryable = true;
          } else if (picks == moved_failure_at) {
            result->error_code = "EXECUTION_FAILED";
            result->motion_started = true;
          } else if (cell_picks < cells) {
            ++cell_picks;
            result->success = true;
          } else {
            result->error_code = "BASKET_EMPTY"; // As ffw_pick: not retryable, nothing moved.
            result->message = "Basket empty in consecutive observations";
          }
          if (hold && result->success) { // As ffw_pick: holds once a path is chosen.
            events.push_back(refine->running() ? "held_pick_during_refine" : "held_pick");
            held_pick = handle;
            held_result = result;
            return;
          }
          if (hold) events.push_back(refine->running() ? "early_result_during_refine" : "early_result");
          else events.push_back("pick");
          if (result->success) handle->succeed(result); else handle->abort(result);
        });
    if (prepare) {
      release_service = node->create_service<std_srvs::srv::Trigger>("/dynamixel_pick/release",
          [this](const std::shared_ptr<rmw_request_id_t> header,
              const std_srvs::srv::Trigger::Request::SharedPtr) {
            events.push_back(refine->running() ? "release_during_refine" : "release");
            if (defer_release_processing) {
              delayed_release_header = header;
            } else {
              process_release(header);
            }
          });
      auto probe = node->create_client<std_srvs::srv::Trigger>("/dynamixel_pick/release");
      ASSERT_TRUE(probe->wait_for_service(2s));
    }
    client = rclcpp_action::create_client<Demo>(node, "/run_demo");
    loop.add_node(node);
    ASSERT_TRUE(client->wait_for_action_server(2s));
    if (separate_backend) {
      auto probe = rclcpp_action::create_client<Pick>(node, "/dynamixel_pick/execute");
      ASSERT_TRUE(probe->wait_for_action_server(2s));
    }
  }
  void process_release(const std::shared_ptr<rmw_request_id_t> & header) {
    ++releases_processed;
    auto response = std::make_shared<std_srvs::srv::Trigger::Response>();
    response->success = held_pick && !refuse_release;
    if (response->success) {
      held_pick->succeed(held_result);
      held_pick.reset();
    }
    if (defer_release_response) {
      delayed_release_header = header;
      delayed_release_response = response;
    } else {
      release_service->send_response(*header, *response);
    }
  }
  double right_grip = 0;    // Right gripper feedback (rad)
  double head_velocity = 0; // head_joint2 feedback (rad/s)
  // One head BODY frame now; three stable frames confirm the tracked cup.
  void feed_cup(double x, double y) {
    msg::CupObservation o;
    o.header.frame_id = config.planning_frame;
    o.header.stamp = node->now();
    o.source = "head";
    o.cup_id = "cup";
    o.observation_type = msg::CupObservation::BODY;
    o.valid = true;
    o.body_position.x = x;
    o.body_position.y = y;
    o.body_position.z = .75;
    o.inner_radius = .045;
    o.position_error = .06;
    o.confidence = .5;
    context->observe_cup(o);
    std::this_thread::sleep_for(1ms);
  }
  void pump() {
    if (cup_at) feed_cup(cup_at->x, cup_at->y);
    sensor_msgs::msg::JointState joints;
    joints.header.stamp = node->now();
    joints.name = {"left_joint", "right_joint", "left_grip", "right_grip", "head_joint2"};
    joints.position = {0, 0, 0, right_grip, 0};
    joints.velocity = {0, 0, 0, 0, head_velocity};
    context->observe_joints(joints);
    if (basket_seen) {
      geometry_msgs::msg::PoseStamped basket;
      basket.header.frame_id = config.planning_frame;
      basket.header.stamp = node->now() - rclcpp::Duration::from_seconds(basket_age);
      basket.pose.orientation.w = 1;
      context->observe_basket(basket);
    }
    if (separate_backend && run_backend) backend_loop.spin_some();
    loop.spin_some();
    if (pending_pick && pending_pick->is_canceling() && !manual_cancel) {
      auto result = std::make_shared<Pick::Result>();
      result->stop_confirmed = true;
      result->error_code = "CANCELLED";
      pending_pick->canceled(result);
      pending_pick.reset();
    }
    if (held_pick && held_pick->is_canceling() && !manual_cancel) finish_held_cancel();
    // Repeated (one sent before the goal response is dropped) but sparse: feedback is taken first and
    // a message every spin would starve the client's goal response (rclcpp_action is_ready order).
    if (held_pick && !held_pick->is_canceling() && ++pumps % 25 == 0) {
      auto feedback = std::make_shared<Pick::Feedback>();
      feedback->phase = "PICK_HOLD";
      held_pick->publish_feedback(feedback);
    }
    std::this_thread::sleep_for(2ms);
  }
  void finish_held_cancel() {
    auto result = std::make_shared<Pick::Result>();
    result->stop_confirmed = true;
    result->error_code = "CANCELLED";
    held_pick->canceled(result);
    held_pick.reset();
  }
  template<class Future> void wait(Future & future) {
    auto end = std::chrono::steady_clock::now() + 5s;
    while (future.wait_for(0s) != std::future_status::ready && std::chrono::steady_clock::now() < end) pump();
    if (future.wait_for(0s) != std::future_status::ready) {
      ADD_FAILURE() << "timed out after 5 s";
      throw std::runtime_error("timed out"); // A later get() would block the test process.
    }
  }
  rclcpp_action::ClientGoalHandle<Demo>::SharedPtr send(const std::string & command = "start") {
    pump();
    Demo::Goal goal;
    goal.command = command;
    goal.cup_id = "cup";
    auto accepted = client->async_send_goal(goal);
    wait(accepted);
    return accepted.get();
  }
  struct SeenFeedback {
    std::string stage, phase, detail;
    int retries;
  };
  std::vector<SeenFeedback> feedback_seen; // Every RunDemo feedback of send_watched() goals.
  rclcpp_action::ClientGoalHandle<Demo>::SharedPtr send_watched(const std::string & command = "start") {
    rclcpp_action::Client<Demo>::SendGoalOptions options;
    options.feedback_callback = [this](auto, const std::shared_ptr<const Demo::Feedback> feedback) {
      feedback_seen.push_back({feedback->stage, feedback->phase, feedback->detail,
          static_cast<int>(feedback->retry_count)});
    };
    pump();
    Demo::Goal goal;
    goal.command = command;
    goal.cup_id = "cup";
    auto accepted = client->async_send_goal(goal, options);
    wait(accepted);
    return accepted.get();
  }
  // Pumps until the manager's detail is this wait; false after 5 s.
  bool reach_detail(const std::string & detail) {
    const auto end = std::chrono::steady_clock::now() + 5s;
    while (TaskManagerTestAccess::detail(*manager) != detail &&
           std::chrono::steady_clock::now() < end) pump();
    return TaskManagerTestAccess::detail(*manager) == detail;
  }
  // Holds the current wait for span; counts the feedback naming it that arrived meanwhile.
  // held() must stay true for the whole span (the wait did not end early).
  int feedback_while(std::chrono::milliseconds span, const std::function<bool()> & held,
      const std::function<bool(const SeenFeedback &)> & names_wait) {
    const auto first = feedback_seen.size();
    const auto end = std::chrono::steady_clock::now() + span;
    while (std::chrono::steady_clock::now() < end) {
      pump();
      if (!held()) {
        ADD_FAILURE() << "the wait ended early";
        return -1;
      }
    }
    return static_cast<int>(std::count_if(feedback_seen.begin() + first, feedback_seen.end(),
        names_wait));
  }
  // True once the stalled current pick has its goal response.
  bool stalled_pick() {
    for (int i = 0; i < 500; ++i) {
      const auto request = TaskManagerTestAccess::current(*manager);
      if (pending_pick && request && request->handle) return true;
      pump();
    }
    return false;
  }
  // Latches a fault now; the demo must end with it and start nothing more, also during span after it.
  void expect_fault_ends(const rclcpp_action::ClientGoalHandle<Demo>::SharedPtr & goal,
      std::chrono::milliseconds span = 200ms) {
    const auto started = [this] {
      return std::vector<std::size_t>{executor.executed.size(), side.order.size(),
          static_cast<std::size_t>(picks), static_cast<std::size_t>(approach->runs),
          static_cast<std::size_t>(refine->runs), static_cast<std::size_t>(pick_cup->runs)};
    };
    const auto before = started();
    TaskManagerTestAccess::latch(*manager, "STOP_UNCONFIRMED", "test fault");
    auto result = client->async_get_result(goal); wait(result);
    EXPECT_FALSE(result.get().result->success);
    EXPECT_EQ(result.get().result->error_code, "STOP_UNCONFIRMED");
    EXPECT_FALSE(result.get().result->can_resume);
    // Ended by the demo tick itself, not by a later start that was refused for the fault.
    EXPECT_NE(result.get().result->message.find("Stopped between stages; grippers unchanged"), std::string::npos) <<
        result.get().result->message;
    const auto end = std::chrono::steady_clock::now() + span;
    while (std::chrono::steady_clock::now() < end) pump();
    EXPECT_EQ(started(), before) << "main steps, side returns, picks, approach, refine, pick cup";
    EXPECT_FALSE(send("resume"));
  }
  void TearDown() override {
    loop.remove_node(node);
    if (separate_backend) backend_loop.remove_node(backend_node);
    for (auto * goal : {&held_pick, &pending_pick}) { // Unfinished goals end here, not in a destructor.
      if (*goal && (*goal)->is_active()) {
        auto result = std::make_shared<Pick::Result>();
        result->stop_confirmed = true;
        if ((*goal)->is_canceling()) (*goal)->canceled(result); else (*goal)->abort(result);
      }
      goal->reset();
    }
    release_service.reset();
    client.reset(); backend.reset(); backend_node.reset(); manager.reset();
    place.reset(); handover_back.reset(); pour.reset(); handover_cup.reset();
    pick_cup.reset(); refine.reset(); approach.reset(); initial.reset(); handover.reset(); context.reset(); node.reset();
  }
};

TEST_F(DemoTest, StartupDoesNotMove) {
  for (int i = 0; i < 30; ++i) pump();
  EXPECT_EQ(picks, 0);
  EXPECT_TRUE(executor.executed.empty());
  EXPECT_EQ(approach->runs, 0);
  EXPECT_EQ(refine->runs, 0);
}

TEST_F(DemoTest, StandaloneCupActionsUseTheirAssignedHeadPose) {
  struct Task {
    std::string action, arm;
    Cup * module;
    std::string head;
  };
  const std::vector<Task> tasks = {
      {"/approach_cup", "left", approach.get(), "look_left"},
      {"/refine_cup", "left", refine.get(), "look_left"},
      {"/pick_cup", "left", pick_cup.get(), "look_left"},
      {"/handover_cup", "left", handover_cup.get(), "look_middle"},
      {"/pour_cup", "right", pour.get(), "look_right"},
      {"/handover_cup_back", "right", handover_back.get(), "look_middle"},
      {"/place_cup", "left", place.get(), "look_left"}};
  for (const auto & task : tasks) {
    auto action_client = rclcpp_action::create_client<action::ApproachCup>(node, task.action);
    ASSERT_TRUE(action_client->wait_for_action_server(2s));
    action::ApproachCup::Goal request;
    request.arm = task.arm;
    request.cup_id = "cup";
    request.execute = true;
    auto accepted = action_client->async_send_goal(request); wait(accepted);
    ASSERT_TRUE(accepted.get());
    auto result = action_client->async_get_result(accepted.get()); wait(result);
    EXPECT_TRUE(result.get().result->success) << task.action;
    EXPECT_EQ(task.module->runs, 1) << task.action;
    ASSERT_FALSE(head.commands.empty()) << task.action;
    EXPECT_EQ(head.commands.back(), task.head) << task.action;
  }
  // Same pose as the previous goal is not sent again.
  EXPECT_EQ(head.commands, (std::vector<std::string>{"look_left", "look_middle",
      "look_right", "look_middle", "look_left"}));
  auto manual = rclcpp_action::create_client<action::Handover>(node, "/handover");
  ASSERT_TRUE(manual->wait_for_action_server(2s));
  action::Handover::Goal manual_goal;
  manual_goal.direction = "right_to_left";
  auto accepted = manual->async_send_goal(manual_goal); wait(accepted);
  ASSERT_TRUE(accepted.get());
  auto result = manual->async_get_result(accepted.get()); wait(result);
  ASSERT_EQ(head.commands.size(), 6u); // The manual handover looks middle.
  EXPECT_EQ(head.commands.back(), "look_middle");
}

TEST_F(DemoTest, StandalonePourStartsWithItsHeadCommandWithoutWaiting) {
  auto action_client = rclcpp_action::create_client<action::ApproachCup>(node, "/pour_cup");
  ASSERT_TRUE(action_client->wait_for_action_server(2s));
  action::ApproachCup::Goal request;
  request.arm = "right";
  request.cup_id = "cup";
  request.execute = true;
  auto accepted = action_client->async_send_goal(request); wait(accepted);
  ASSERT_TRUE(accepted.get());
  EXPECT_EQ(pour->runs, 1); // Started in the acceptance callback that sent the head goal.
  EXPECT_EQ(head.commands, (std::vector<std::string>{"look_right"}));
  auto result = action_client->async_get_result(accepted.get()); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_TRUE(head.in_flight); // The head goal never finished.
  EXPECT_TRUE(manager->can_shutdown());
}

TEST_F(DemoTest, StandalonePourRunsWhenHeadCommandIsRefused) {
  head.refuse = true;
  auto action_client = rclcpp_action::create_client<action::ApproachCup>(node, "/pour_cup");
  ASSERT_TRUE(action_client->wait_for_action_server(2s));
  action::ApproachCup::Goal request;
  request.arm = "right";
  request.cup_id = "cup";
  request.execute = true;
  auto accepted = action_client->async_send_goal(request); wait(accepted);
  ASSERT_TRUE(accepted.get());
  auto result = action_client->async_get_result(accepted.get()); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(pour->runs, 1);
  EXPECT_EQ(head.commands, (std::vector<std::string>{"look_right"}));
}

TEST_F(DemoTest, CupPreviewSendsNoHeadCommand) {
  auto action_client = rclcpp_action::create_client<action::ApproachCup>(node, "/pour_cup");
  ASSERT_TRUE(action_client->wait_for_action_server(2s));
  action::ApproachCup::Goal request;
  request.arm = "right";
  request.cup_id = "cup";
  request.execute = false;
  auto accepted = action_client->async_send_goal(request); wait(accepted);
  ASSERT_TRUE(accepted.get());
  auto result = action_client->async_get_result(accepted.get()); wait(result);
  EXPECT_EQ(pour->runs, 1);
  EXPECT_TRUE(head.commands.empty());
}

TEST_F(DemoTest, FullDemoRunsEveryStageWhenHeadCommandsAreRefused) {
  head.refuse = true;
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_FALSE(manager->demo_faulted());
  EXPECT_EQ(picks, 2);
  EXPECT_EQ(executor.executed,
      (std::vector<std::string>{"initial_test", "handover_test", "initial_test"}));
  EXPECT_EQ(place->runs, 1);
  // Nothing was sent, so each stage tries its pose again.
  EXPECT_EQ(head.commands,
      (std::vector<std::string>{"look_right", "look_middle", "look_left", "look_left",
          "look_right", "look_left", "look_middle", "look_right", "look_middle", "look_left"}));
  auto again = send(); ASSERT_TRUE(again); // No latch from refused head commands.
  auto finished = client->async_get_result(again); wait(finished);
  EXPECT_TRUE(finished.get().result->success);
}

TEST_F(DemoTest, InitialOnlyNeedsNoPickBackendAndStopsBeforePick) {
  backend.reset();
  auto goal = send("initial"); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(result.get().result->last_completed_stage, "INITIALIZE_ROBOT");
  EXPECT_FALSE(result.get().result->can_resume);
  EXPECT_EQ(executor.executed, (std::vector<std::string>{"initial_test"}));
  EXPECT_EQ(picks, 0);
  EXPECT_EQ(approach->runs, 0);
  EXPECT_EQ(refine->runs, 0);
  EXPECT_FALSE(send("resume"));
}

TEST_F(DemoTest, InitialStageWaitsForATurningHeadToStop) {
  backend.reset();
  head_velocity = .1; // look_right still turning when the initial stage is due
  auto goal = send("initial"); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal);
  for (auto end = std::chrono::steady_clock::now() + 300ms; std::chrono::steady_clock::now() < end;)
    pump();
  EXPECT_TRUE(executor.executed.empty()); // Not started, not failed.
  EXPECT_GE(head.cancels, 1);
  head_velocity = 0;
  wait(result);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(executor.executed, (std::vector<std::string>{"initial_test"}));
}

TEST_F(DemoTest, InitialPoseSendsNoHeadCommandAndCancelsTheLiveOne) {
  auto action_client = rclcpp_action::create_client<action::ApproachCup>(node, "/pour_cup");
  ASSERT_TRUE(action_client->wait_for_action_server(2s));
  action::ApproachCup::Goal request;
  request.arm = "right";
  request.cup_id = "cup";
  request.execute = true;
  auto accepted = action_client->async_send_goal(request); wait(accepted);
  ASSERT_TRUE(accepted.get());
  auto poured = action_client->async_get_result(accepted.get()); wait(poured);
  ASSERT_TRUE(head.in_flight);
  auto goal = send("initial"); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(head.commands, (std::vector<std::string>{"look_right"}));
  EXPECT_EQ(head.cancels, 1);
  EXPECT_FALSE(head.in_flight);
  // The initial sequence left the head at look_middle; a middle task sends nothing.
  auto back = rclcpp_action::create_client<action::ApproachCup>(node, "/handover_cup_back");
  ASSERT_TRUE(back->wait_for_action_server(2s));
  auto sent = back->async_send_goal(request); wait(sent);
  ASSERT_TRUE(sent.get());
  auto done = back->async_get_result(sent.get()); wait(done);
  EXPECT_EQ(head.commands, (std::vector<std::string>{"look_right"}));
}

TEST_F(DemoTest, InitialPoseReleasesHeldCupModelBeforeOpeningGrippers) {
  auto goal = send("initial"); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  ASSERT_EQ(scene.applied.size(), 1u);
  const auto & release = scene.applied[0];
  ASSERT_EQ(release.robot_state.attached_collision_objects.size(), 1u);
  const auto & held = release.robot_state.attached_collision_objects[0].object;
  EXPECT_EQ(held.id, "demo_place_cup");
  EXPECT_EQ(held.operation, held.REMOVE);
  ASSERT_EQ(release.world.collision_objects.size(), 1u);
  EXPECT_EQ(release.world.collision_objects[0].id, "demo_place_cup");
  EXPECT_EQ(release.world.collision_objects[0].operation, held.REMOVE);
  EXPECT_EQ(executor.executed, (std::vector<std::string>{"initial_test"}));
}

TEST_F(DemoTest, InitialPoseDoesNotMoveWhenCupModelReleaseFails) {
  scene.outcome = {ExecutionState::Failed, "SCENE_REJECTED", "test rejection"};
  auto goal = send("initial"); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  EXPECT_EQ(result.get().result->error_code, "SCENE_REJECTED");
  EXPECT_TRUE(executor.executed.empty());
}

TEST_F(DemoTest, InitialOnlyCanBeCancelledWithoutStartingPick) {
  executor.stall = true;
  auto goal = send("initial"); ASSERT_TRUE(goal);
  for (int i = 0; i < 50 && executor.executed.empty(); ++i) pump();
  ASSERT_FALSE(executor.executed.empty());
  auto cancel = client->async_cancel_goal(goal); wait(cancel);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(picks, 0);
}

TEST_F(DemoTest, SequencesAllMotionsAndRetriesOnlyFailedStage) {
  pick_failures = 1;
  approach->failures = 1;
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(picks, 3); // Failed, cell, then the empty-basket check.
  EXPECT_EQ(executor.executed,
      (std::vector<std::string>{"initial_test", "handover_test", "initial_test"}));
  // Stage order; retries and REFINE_CUP repeat no pose; initial stages send none.
  EXPECT_EQ(head.commands,
      (std::vector<std::string>{"look_right", "look_middle", "look_left", "look_right",
          "look_left", "look_middle", "look_right", "look_middle", "look_left"}));
  EXPECT_EQ(head.cancels, 2); // INITIALIZE_ROBOT and RETURN_INITIAL.
  EXPECT_FALSE(head.in_flight);
  EXPECT_EQ(approach->runs, 2);
  EXPECT_EQ(refine->runs, 1);
  EXPECT_EQ(pick_cup->runs, 1);
  EXPECT_EQ(result.get().result->holding_state, "UNVERIFIED");
  EXPECT_EQ(pick_cup->requested_arm, "left");
  // Cup routine after the pick: each hand that holds or takes the cup, once.
  EXPECT_EQ(handover_cup->runs, 1);
  EXPECT_EQ(handover_cup->requested_arm, "left");
  EXPECT_EQ(pour->runs, 1);
  EXPECT_EQ(pour->requested_arm, "right");
  EXPECT_EQ(handover_back->runs, 1);
  EXPECT_EQ(handover_back->requested_arm, "right");
  EXPECT_EQ(place->runs, 1);
  EXPECT_EQ(place->requested_arm, "left");
  EXPECT_EQ(result.get().result->last_completed_stage, "RETURN_INITIAL");
}
TEST_F(DemoTest, CupPickRetriesOnlyMissingCup) {
  pick_cup->failures = 1;
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(pick_cup->runs, 2);
  EXPECT_EQ(executor.executed.size(), 3u);
}
TEST_F(DemoTest, CupPickExecutionFailureStopsWithoutResume) {
  pick_cup->failures = 1;
  pick_cup->failure = "EXECUTION_FAILED";
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  EXPECT_FALSE(result.get().result->can_resume);
  EXPECT_EQ(result.get().result->last_completed_stage, "REFINE_CUP");
  EXPECT_EQ(pick_cup->runs, 1);
  EXPECT_EQ(picks, 2); // Cell and empty-basket check.
  EXPECT_EQ(refine->runs, 1);
}
TEST_F(DemoTest, EmptyCupGraspWaitsForTheOperatorWithoutStageRetry) {
  pick_cup->failures = 1;
  pick_cup->failure = "CUP_GRASP_EMPTY"; // Menu 6 already grasped again 3 times.
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  ASSERT_TRUE(result.get().result->can_resume);
  EXPECT_EQ(result.get().result->error_code, "CUP_GRASP_EMPTY");
  EXPECT_EQ(pick_cup->runs, 1);
  auto resumed = send("resume"); ASSERT_TRUE(resumed);
  auto finished = client->async_get_result(resumed); wait(finished);
  EXPECT_TRUE(finished.get().result->success);
  EXPECT_EQ(pick_cup->runs, 2); // r runs menu 6 again.
}
// approach.cup_moved_recoveries 0: CUP_MOVED waits for the operator as before.
class DemoNoCupRecoveryTest : public DemoTest {
protected:
  void SetUp() override {
    cup_recoveries = 0;
    DemoTest::SetUp();
  }
};

// CUP_MOVED recovery: the left return runs (fake side), a short cup wait.
class DemoCupRecoveryTest : public DemoTest {
protected:
  void SetUp() override {
    if (cup_timeout == 0) cup_timeout = 2.0;
    DemoTest::SetUp();
    side.left_supported = true;
    refine->failures = 1;
    refine->failure = "CUP_MOVED";
  }
  // Pumps until the left arm is home and the new cup is awaited.
  bool cup_waiting() {
    for (int i = 0; i < 1000; ++i) {
      if (TaskManagerTestAccess::cup_waiting(*manager)) return true;
      pump();
    }
    return false;
  }
};

class DemoCupRecoveryTimeoutTest : public DemoCupRecoveryTest {
protected:
  void SetUp() override {
    cup_timeout = .2;
    DemoCupRecoveryTest::SetUp();
  }
};

// Cup view found no usable cup (APPROACH_CUP CUP_VIEW_FAILED): same recovery as CUP_MOVED.
class DemoCupViewRecoveryTest : public DemoTest {
protected:
  void SetUp() override {
    cup_timeout = 2.0;
    DemoTest::SetUp();
    side.left_supported = true;
    approach->failures = 1;
    approach->failure = "CUP_VIEW_FAILED";
  }
};

TEST_F(DemoCupViewRecoveryTest, FailedViewGoesHomeMeasuresAndApproachesAgain) {
  for (int i = 0; i < 3; ++i) feed_cup(.40, .10); // Saved cup from before the view.
  geometry_msgs::msg::Point cup;
  cup.x = .45;
  cup_at = cup; // A new estimate once the left arm is home.
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success) << result.get().result->message;
  EXPECT_EQ(approach->runs, 2);
  EXPECT_EQ(refine->runs, 1); // No release at the failed view.
  EXPECT_TRUE(approach->cup_after.has_value()); // The recovery approach skips the view.
  ASSERT_GE(side.order.size(), 4u);
  EXPECT_EQ(side.order[0], "right_return");
  EXPECT_EQ(side.order[1], "left_return");    // Home holding the cell.
  EXPECT_EQ(side.order[2], kCupRecoverVia);   // Then the via before the approach.
  EXPECT_EQ(side.order[3], "left_return");    // After the round.
  // No second right return for the recovery; PLACE_CUP's own right_return comes later.
  EXPECT_EQ(static_cast<int>(std::count(side.order.begin(), side.order.begin() + 4, "right_return")), 1);
}

TEST_F(DemoNoCupRecoveryTest, FailedViewWithoutRecoveriesWaitsForTheOperator) {
  approach->failures = 1;
  approach->failure = "CUP_VIEW_FAILED";
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  ASSERT_TRUE(result.get().result->can_resume);
  EXPECT_EQ(result.get().result->error_code, "CUP_VIEW_FAILED");
  EXPECT_EQ(approach->runs, 1); // No stage retry.
  EXPECT_EQ(side.left_starts, 0);
  auto resumed = send("resume"); ASSERT_TRUE(resumed);
  auto finished = client->async_get_result(resumed); wait(finished);
  EXPECT_TRUE(finished.get().result->success) << finished.get().result->message;
  EXPECT_EQ(approach->runs, 2);
}

TEST_F(DemoNoCupRecoveryTest, MovedCupWaitsForTheOperatorWithoutStageRetry) {
  refine->failures = 1;
  refine->failure = "CUP_MOVED"; // Cup check: rim not found or too far; the cell is still held.
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  ASSERT_TRUE(result.get().result->can_resume);
  EXPECT_EQ(result.get().result->error_code, "CUP_MOVED");
  EXPECT_EQ(result.get().result->last_completed_stage, "APPROACH_CUP");
  EXPECT_EQ(result.get().result->message.find("recoveries"), std::string::npos);
  EXPECT_EQ(refine->runs, 1);
  EXPECT_EQ(approach->runs, 1);
  EXPECT_EQ(side.left_starts, 0);
  EXPECT_TRUE(demo_operator_only("REFINE_CUP", "CUP_MOVED"));
  EXPECT_FALSE(demo_can_retry("REFINE_CUP", "CUP_MOVED"));
}

TEST_F(DemoCupRecoveryTest, RecoveryApproachesAgainOnlyWithANewCupEstimate) {
  for (int i = 0; i < 3; ++i) feed_cup(.40, .10); // Saved cup from before the recovery.
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal);
  ASSERT_TRUE(cup_waiting());
  // The left arm went home holding the cell; the right arm did not return again.
  EXPECT_EQ(side.order, (std::vector<std::string>{"right_return", "left_return"}));
  EXPECT_EQ(refine->runs, 1);
  for (int i = 0; i < 50; ++i) pump(); // Only the saved cup: no approach.
  for (int i = 0; i < 300 && context->snapshot().task_state != "RECOVERING"; ++i) pump();
  EXPECT_EQ(approach->runs, 1);
  EXPECT_TRUE(TaskManagerTestAccess::cup_waiting(*manager));
  EXPECT_EQ(context->snapshot().task_state, "RECOVERING");
  geometry_msgs::msg::Point moved;
  moved.x = .45;
  moved.y = .12;
  side.stall_left = true; // Holds the via move until released.
  cup_at = moved;
  for (int i = 0; i < 1000 && side.order.size() < 3; ++i) pump();
  ASSERT_EQ(side.order.size(), 3u);
  EXPECT_EQ(side.order[2], kCupRecoverVia); // After the new cup, before the approach.
  for (int i = 0; i < 50; ++i) pump();
  EXPECT_EQ(approach->runs, 1); // APPROACH_CUP waits for left_home_via.
  EXPECT_EQ(context->snapshot().phase, "CUP_RECOVERY");
  side.stall_left = false;
  for (int i = 0; i < 1000 && approach->runs < 2; ++i) pump();
  ASSERT_EQ(approach->runs, 2);
  EXPECT_LT(TaskManagerTestAccess::left_seconds(*manager), 0); // Not a round's left return.
  wait(result);
  EXPECT_TRUE(result.get().result->success) << result.get().result->message;
  EXPECT_EQ(approach->runs, 2);
  EXPECT_EQ(refine->runs, 2);
  EXPECT_TRUE(approach->cup_after.has_value()); // FIND_CUP ignores the cup saved before.
  ASSERT_GE(side.order.size(), 4u);
  EXPECT_EQ(side.order[3], "left_return"); // After the round; no second right return.
}

TEST_F(DemoCupRecoveryTimeoutTest, NoNewCupEndsResumableAtApproach) {
  for (int i = 0; i < 3; ++i) feed_cup(.40, .10); // Only the saved cup.
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  ASSERT_TRUE(result.get().result->can_resume);
  EXPECT_EQ(result.get().result->error_code, "CUP_NOT_FOUND");
  EXPECT_EQ(result.get().result->last_completed_stage, "APPROACH_CUP");
  EXPECT_NE(result.get().result->message.find("Cup recovery 1/2"), std::string::npos)
      << result.get().result->message;
  EXPECT_EQ(approach->runs, 1);
  EXPECT_EQ(side.order, (std::vector<std::string>{"right_return", "left_return"}));
  geometry_msgs::msg::Point moved;
  moved.x = .45;
  cup_at = moved;
  side.stall_left = true;
  auto resumed = send("resume"); ASSERT_TRUE(resumed);
  for (int i = 0; i < 1000 && side.order.size() < 3; ++i) pump();
  ASSERT_EQ(side.order.size(), 3u);
  EXPECT_EQ(side.order[2], kCupRecoverVia); // The resume moves to left_home_via first.
  for (int i = 0; i < 50; ++i) pump();
  EXPECT_EQ(approach->runs, 1);
  side.stall_left = false;
  auto finished = client->async_get_result(resumed); wait(finished);
  EXPECT_TRUE(finished.get().result->success) << finished.get().result->message;
  EXPECT_EQ(approach->runs, 2);
  EXPECT_TRUE(approach->cup_after.has_value()); // The resumed approach still needs a new cup.
  EXPECT_EQ(refine->runs, 2);
  ASSERT_GE(side.order.size(), 4u);
  EXPECT_EQ(side.order[3], "left_return"); // The resume sent no right return either.
}

TEST_F(DemoCupRecoveryTest, MovedAgainAfterTheLimitWaitsForTheOperator) {
  refine->failures = 3;
  geometry_msgs::msg::Point cup;
  cup.x = .45;
  cup_at = cup; // A new estimate after every recovery.
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  ASSERT_TRUE(result.get().result->can_resume);
  EXPECT_EQ(result.get().result->error_code, "CUP_MOVED");
  EXPECT_NE(result.get().result->message.find("after 2 recoveries"), std::string::npos)
      << result.get().result->message;
  EXPECT_EQ(side.left_starts, 4); // Each recovery: left_return, then left_recover_via.
  EXPECT_EQ(approach->runs, 3);
  EXPECT_EQ(refine->runs, 3);
  EXPECT_EQ(static_cast<int>(std::count(side.order.begin(), side.order.end(), "right_return")), 1);
  auto resumed = send("resume"); ASSERT_TRUE(resumed);
  auto finished = client->async_get_result(resumed); wait(finished);
  EXPECT_TRUE(finished.get().result->success) << finished.get().result->message;
  EXPECT_EQ(refine->runs, 4); // The operator resume checks the cup again.
}

TEST_F(DemoCupRecoveryTest, RefusedLeftReturnEndsResumableAtRefine) {
  side.refuse_left = true;
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  ASSERT_TRUE(result.get().result->can_resume);
  EXPECT_EQ(result.get().result->error_code, "SIDE_BEFORE_MOTION");
  EXPECT_EQ(approach->runs, 1);
  side.refuse_left = false;
  auto resumed = send("resume"); ASSERT_TRUE(resumed);
  auto finished = client->async_get_result(resumed); wait(finished);
  EXPECT_TRUE(finished.get().result->success) << finished.get().result->message;
  EXPECT_EQ(refine->runs, 2); // Nothing moved: REFINE_CUP checks the cup again.
}

TEST_F(DemoCupRecoveryTest, RefusedViaEndsResumableAtApproachAndTheResumeMovesFirst) {
  side.refuse_only = kCupRecoverVia;
  geometry_msgs::msg::Point cup;
  cup.x = .45;
  cup_at = cup; // A new estimate right after the left arm is home.
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  ASSERT_TRUE(result.get().result->can_resume);
  EXPECT_EQ(result.get().result->error_code, "SIDE_BEFORE_MOTION");
  EXPECT_NE(result.get().result->message.find("left_home_via"), std::string::npos)
      << result.get().result->message;
  EXPECT_EQ(approach->runs, 1); // The recovery approach never started.
  EXPECT_EQ(side.order,
      (std::vector<std::string>{"right_return", "left_return", kCupRecoverVia}));
  side.refuse_only.clear();
  auto resumed = send("resume"); ASSERT_TRUE(resumed);
  auto finished = client->async_get_result(resumed); wait(finished);
  EXPECT_TRUE(finished.get().result->success) << finished.get().result->message;
  EXPECT_EQ(approach->runs, 2);
  ASSERT_GE(side.order.size(), 4u);
  EXPECT_EQ(side.order[3], kCupRecoverVia); // Via again before the resumed approach.
}

TEST_F(DemoCupRecoveryTest, CancelDuringTheLeftReturnStopsIt) {
  side.stall_left = true;
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal);
  for (int i = 0; i < 1000 && side.left_starts == 0; ++i) pump();
  ASSERT_EQ(side.left_starts, 1);
  for (int i = 0; i < 300 && context->snapshot().task_state != "RECOVERING"; ++i) pump();
  EXPECT_EQ(context->snapshot().task_state, "RECOVERING");
  EXPECT_EQ(context->snapshot().phase, "CUP_RECOVERY");
  auto cancel = client->async_cancel_goal(goal); wait(cancel);
  wait(result);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(result.get().result->error_code, "CANCELLED");
  EXPECT_GE(side.cancels, 1);
  EXPECT_EQ(approach->runs, 1);
}

TEST(DemoRecovery, CupRecoveryOnlyForMovedCupWithinTheLimit) {
  EXPECT_TRUE(demo_cup_recovery("REFINE_CUP", "CUP_MOVED", 0, 2));
  EXPECT_TRUE(demo_cup_recovery("REFINE_CUP", "CUP_MOVED", 1, 2));
  EXPECT_FALSE(demo_cup_recovery("REFINE_CUP", "CUP_MOVED", 2, 2));
  EXPECT_FALSE(demo_cup_recovery("REFINE_CUP", "CUP_MOVED", 0, 0));
  EXPECT_FALSE(demo_cup_recovery("REFINE_CUP", "WRIST_INPUT_MISSING", 0, 2));
  EXPECT_FALSE(demo_cup_recovery("PICK_CUP", "CUP_MOVED", 0, 2));
  EXPECT_TRUE(demo_cup_recovery("APPROACH_CUP", "CUP_VIEW_FAILED", 0, 2));
  EXPECT_FALSE(demo_cup_recovery("APPROACH_CUP", "CUP_VIEW_FAILED", 2, 2));
  EXPECT_FALSE(demo_cup_recovery("APPROACH_CUP", "CUP_MOVED", 0, 2));
  EXPECT_FALSE(demo_cup_recovery("REFINE_CUP", "CUP_VIEW_FAILED", 0, 2));
  EXPECT_TRUE(cup_recovery_config_error(2, 5.0).empty());
  EXPECT_TRUE(cup_recovery_config_error(0, 30.0).empty());
  EXPECT_TRUE(cup_recovery_config_error(5, .1).empty());
  EXPECT_FALSE(cup_recovery_config_error(-1, 5.0).empty());
  EXPECT_FALSE(cup_recovery_config_error(6, 5.0).empty());
  EXPECT_FALSE(cup_recovery_config_error(2, 0.0).empty());
  EXPECT_FALSE(cup_recovery_config_error(2, 30.5).empty());
  EXPECT_FALSE(cup_recovery_config_error(2, std::nan("")).empty());
}
TEST_F(DemoTest, ExhaustedObservationRetriesResumeWithoutRepicking) {
  approach->failures = 3;
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  ASSERT_TRUE(result.get().result->can_resume);
  EXPECT_EQ(picks, 1);
  auto resumed = send("resume"); ASSERT_TRUE(resumed);
  auto finished = client->async_get_result(resumed); wait(finished);
  EXPECT_TRUE(finished.get().result->success);
  EXPECT_EQ(picks, 2); // No repick; only the empty-basket check after the round.
  EXPECT_EQ(executor.executed.size(), 3u);
}
TEST_F(DemoTest, PickOnlyCanContinueWithHandover) {
  const auto initial_sequence = config.motion_sequences.at("initial_pose");
  config.motion_sequences.erase("initial_pose"); // Pick must not require an initialization sequence.
  auto goal = send("pick"); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_TRUE(executor.executed.empty());
  EXPECT_EQ(head.commands, (std::vector<std::string>{"look_right"}));
  config.motion_sequences["initial_pose"] = initial_sequence; // Full continuation returns here.
  auto resumed = send("resume"); ASSERT_TRUE(resumed);
  auto finished = client->async_get_result(resumed); wait(finished);
  EXPECT_TRUE(finished.get().result->success);
  EXPECT_EQ(picks, 2); // The resumed round ends with the empty-basket check.
  EXPECT_EQ(executor.executed, (std::vector<std::string>{"handover_test", "initial_test"}));
  EXPECT_EQ(head.commands,
      (std::vector<std::string>{"look_right", "look_middle", "look_left", "look_right",
          "look_left", "look_middle", "look_right", "look_middle", "look_left"}));
}
TEST(GraspState, AngleFirstThenDepth) {
  const GraspLimits limits;
  EXPECT_EQ(judge_grasp(0.781, 1.0, limits), GraspState::Held);
  EXPECT_EQ(judge_grasp(0.749, 0.0, limits), GraspState::Empty);  // One finger folded.
  EXPECT_EQ(judge_grasp(0.999, 0.65, limits), GraspState::Empty); // Closed fingertips look near.
  EXPECT_EQ(judge_grasp(0.999, std::nullopt, limits), GraspState::Empty);
  EXPECT_EQ(judge_grasp(0.781, std::nullopt, limits), GraspState::Unknown);
  EXPECT_EQ(judge_grasp(std::nullopt, 1.0, limits), GraspState::Unknown);
}

// Menu 2 with a check_grasp answer: the pick result does not depend on it.
class DemoGraspTest : public DemoTest {
protected:
  using Check = ffw_vision_msgs::srv::CheckGrasp;
  rclcpp::Service<Check>::SharedPtr service;
  int requests = 0;
  void serve(double near, double valid, int unmeasured = 0) {
    service = node->create_service<Check>("/ffw_grasp/right_wrist/check_grasp",
        [this, near, valid, unmeasured](Check::Request::ConstSharedPtr request, Check::Response::SharedPtr response) {
          EXPECT_GT(request->not_before.sec, 0);
          response->measured = ++requests > unmeasured;
          response->near = near;
          response->valid = valid;
        });
  }
  std::optional<GraspState> pick_and_check() {
    auto goal = send("pick");
    EXPECT_TRUE(goal);
    if (!goal) return std::nullopt;
    auto result = client->async_get_result(goal); wait(result);
    EXPECT_TRUE(result.get().result->success); // Never waits for the check.
    for (int i = 0; i < 700 && !TaskManagerTestAccess::grasp(*manager); ++i) pump();
    return TaskManagerTestAccess::grasp(*manager);
  }
  void TearDown() override {
    service.reset();
    DemoTest::TearDown();
  }
};

TEST_F(DemoGraspTest, NearDepthIsHeld) {
  right_grip = .78;
  serve(1.0, 1.0);
  EXPECT_EQ(pick_and_check(), GraspState::Held);
}

TEST_F(DemoGraspTest, FoldedFingerIsEmpty) {
  right_grip = .75;
  serve(0.0, 1.0);
  EXPECT_EQ(pick_and_check(), GraspState::Empty);
}

TEST_F(DemoGraspTest, ClosedHandIsEmptyWithoutAsking) {
  right_grip = .999;
  serve(1.0, 1.0);
  EXPECT_EQ(pick_and_check(), GraspState::Empty);
  EXPECT_EQ(requests, 0);
}

TEST_F(DemoGraspTest, AsksAgainUntilAFrameIsMeasured) {
  right_grip = .78;
  serve(1.0, 1.0, 2);
  EXPECT_EQ(pick_and_check(), GraspState::Held);
  EXPECT_EQ(requests, 3);
}

TEST_F(DemoGraspTest, TooFewDepthPixelsIsUnknown) {
  right_grip = .78;
  serve(1.0, 0.2);
  EXPECT_EQ(pick_and_check(), GraspState::Unknown);
}

TEST_F(DemoGraspTest, MissingServiceIsUnknown) {
  right_grip = .78;
  EXPECT_EQ(pick_and_check(), GraspState::Unknown);
}

TEST_F(DemoGraspTest, SwitchOffOnlyLogsAnEmptyGrasp) {
  right_grip = .75;
  serve(0.0, 1.0);
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(goals, (std::vector<std::string>{"pick", "pick"})); // The second one ends the rounds.
}

// demo.grasp_check.recover on: every pick answer comes from nears (the last one repeats).
class DemoGraspRecoverTest : public DemoGraspTest {
protected:
  std::vector<double> nears;
  void SetUp() override {
    grasp_recover = true;
    DemoGraspTest::SetUp();
    right_grip = .78;
  }
  void answer(std::vector<double> values) {
    nears = std::move(values);
    service = node->create_service<Check>("/ffw_grasp/right_wrist/check_grasp",
        [this](Check::Request::ConstSharedPtr, Check::Response::SharedPtr response) {
          response->measured = true;
          response->near = nears[std::min<size_t>(requests++, nears.size() - 1)];
          response->valid = 1.0;
        });
  }
  Demo::Result::SharedPtr run(const std::string & command = "start") {
    auto goal = send(command);
    EXPECT_TRUE(goal);
    if (!goal) return std::make_shared<Demo::Result>();
    auto result = client->async_get_result(goal); wait(result);
    return result.get().result;
  }
};

TEST_F(DemoGraspRecoverTest, HeldGoesOnToTheHandover) {
  answer({1.0});
  EXPECT_TRUE(run()->success);
  EXPECT_EQ(goals, (std::vector<std::string>{"pick", "pick"}));
}

TEST_F(DemoGraspRecoverTest, EmptyRecoversBeforeTheHandover) {
  cells = 2; // Both picks end as a completed motion; only the second one holds a cell.
  answer({0.0, 1.0});
  EXPECT_TRUE(run()->success);
  EXPECT_EQ(goals, (std::vector<std::string>{"pick", "recover", "pick"}));
  EXPECT_EQ(std::count(executor.executed.begin(), executor.executed.end(), "handover_test"), 1);
  EXPECT_GE(executor.discards, 1);
}

TEST_F(DemoGraspRecoverTest, ThirdEmptySkipsTheCellUntilOneIsHeld) {
  cells = 4;
  answer({0.0, 0.0, 0.0, 1.0});
  EXPECT_TRUE(run()->success);
  EXPECT_EQ(goals, (std::vector<std::string>{
                       "pick", "recover", "recover", "recover+skip+keep", "pick"}));
  EXPECT_EQ(std::count(executor.executed.begin(), executor.executed.end(), "handover_test"), 1);
}

TEST_F(DemoGraspRecoverTest, OnlySkippedCellsLeftWaitsForTheOperator) {
  cells = 9;
  plan_fails_after = 3;
  answer({0.0});
  const auto stopped = run();
  EXPECT_FALSE(stopped->success);
  EXPECT_EQ(stopped->error_code, "PICK_PLAN_FAILED");
  EXPECT_TRUE(stopped->can_resume);
  EXPECT_EQ(goals, (std::vector<std::string>{"pick", "recover", "recover", "recover+skip+keep",
                       "pick+keep", "pick+keep"})); // demo.max_retries keep the skip.
  EXPECT_TRUE(executor.executed.empty() || executor.executed.back() == "initial_test");
  plan_fails_after = 0;
  answer({1.0});
  cells = cell_picks + 1;
  goals.clear();
  EXPECT_TRUE(run("resume")->success);
  EXPECT_EQ(goals, (std::vector<std::string>{"pick", "pick"})); // Skips forgotten.
}

TEST_F(DemoGraspRecoverTest, UnknownGoesOnToTheHandover) {
  EXPECT_TRUE(run()->success); // No check_grasp service.
  EXPECT_EQ(goals, (std::vector<std::string>{"pick", "pick"}));
}

TEST_F(DemoGraspRecoverTest, PickOnlyReportsEmptyAndStops) {
  answer({0.0});
  const auto result = run("pick");
  EXPECT_FALSE(result->success);
  EXPECT_EQ(result->error_code, "GRASP_EMPTY");
  EXPECT_FALSE(result->can_resume);
  EXPECT_EQ(goals, (std::vector<std::string>{"pick"}));
}

TEST_F(DemoGraspRecoverTest, CancelDuringTheRecoveryEndsTheDemo) {
  cells = 9;
  stall_pick_at = 2;
  answer({0.0});
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal);
  for (int i = 0; i < 500 && picks < 2; ++i) pump();
  ASSERT_TRUE(stalled_pick());
  auto cancel = client->async_cancel_goal(goal); wait(cancel);
  wait(result);
  EXPECT_EQ(result.get().result->error_code, "CANCELLED");
  EXPECT_EQ(goals, (std::vector<std::string>{"pick", "recover"}));
}

TEST_F(DemoTest, PlaceRetreatPhaseTurnsTheHeadRightBeforeThePlaceEnds) {
  place->last_phase = "PLACE_RETREAT";
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  // PLACE_CUP looks left, then its retreat phase looks right; other phases send nothing.
  EXPECT_EQ(head.commands,
      (std::vector<std::string>{"look_right", "look_middle", "look_left", "look_right",
          "look_left", "look_middle", "look_right", "look_middle", "look_left", "look_right"}));
}

// Head goals of a full demo whose head accepts every command (no PLACE_RETREAT phase).
const std::vector<std::string> full_demo_head = {"look_right", "look_middle", "look_left",
    "look_right", "look_left", "look_middle", "look_right", "look_middle", "look_left"};

// demo.blend_cup_lift_into_handover on; /handover_cup offers its path, /pick_cup accepts it.
class DemoBlendTest : public DemoTest {
protected:
  void SetUp() override {
    blend = true;
    DemoTest::SetUp();
    Step ready, insert;
    ready.name = "cup_ready";
    insert.name = "cup_insert_joint";
    handover_cup->offered = {ready, insert};
    pick_cup->blendable = true;
  }
};

TEST_F(DemoBlendTest, PickRunsTheHandoverPathAndHandoverStartsAtTheGrasp) {
  pick_cup->last_phase = "PICK_TO_HANDOVER";
  std::vector<std::string> head_at_pick_end;
  pick_cup->may_finish = [&] {
    head_at_pick_end = head.commands;
    return true;
  };
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success) << result.get().result->message;
  EXPECT_EQ(pick_cup->received, (std::vector<std::string>{"cup_ready", "cup_insert_joint"}));
  EXPECT_EQ(pick_cup->receiver, "right");
  EXPECT_EQ(handover_cup->runs, 1);
  EXPECT_EQ(handover_cup->after_insert, 1);
  ASSERT_FALSE(head_at_pick_end.empty());
  EXPECT_EQ(head_at_pick_end.back(), "look_middle"); // PICK_CUP/PICK_TO_HANDOVER, mid-pick.
  EXPECT_EQ(head.commands, full_demo_head); // HANDOVER_CUP finds the head already there.
}

TEST_F(DemoTest, BlendSettingOffKeepsTheSeparateLiftHandoverAndHeadOrder) {
  Step ready;
  ready.name = "cup_ready";
  handover_cup->offered = {ready};
  pick_cup->blendable = true;
  pick_cup->last_phase = "PICK_TO_HANDOVER"; // Not a listed head key here.
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_TRUE(pick_cup->received.empty());
  EXPECT_EQ(handover_cup->after_insert, 0);
  EXPECT_EQ(head.commands, full_demo_head);
}

TEST_F(DemoBlendTest, NothingOfferedOrNotRunKeepsTheSeparateHandover) {
  handover_cup->offered.clear(); // e.g. cup_handover_continuous false
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_TRUE(pick_cup->received.empty());
  EXPECT_EQ(handover_cup->after_insert, 0);
  Step ready;
  ready.name = "cup_ready";
  handover_cup->offered = {ready};
  pick_cup->blend_runs = false; // Accepted, then rejected before motion: the plain lift ran.
  auto again = send(); ASSERT_TRUE(again);
  auto finished = client->async_get_result(again); wait(finished);
  EXPECT_TRUE(finished.get().result->success);
  EXPECT_EQ(pick_cup->received, std::vector<std::string>{"cup_ready"});
  EXPECT_EQ(handover_cup->after_insert, 0);
}

TEST_F(DemoBlendTest, ResumedHandoverStillStartsAtTheGrasp) {
  handover_cup->refuse_start = true; // Nothing moved: the demo stops resumable.
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  ASSERT_TRUE(result.get().result->can_resume);
  EXPECT_EQ(result.get().result->last_completed_stage, "PICK_CUP");
  handover_cup->refuse_start = false;
  auto resumed = send("resume"); ASSERT_TRUE(resumed);
  auto finished = client->async_get_result(resumed); wait(finished);
  EXPECT_TRUE(finished.get().result->success);
  EXPECT_EQ(pick_cup->runs, 1); // The cup is never picked again.
  EXPECT_EQ(handover_cup->after_insert, 1);
}

TEST_F(DemoBlendTest, BlendedPickFailureStopsWithoutResume) {
  pick_cup->failures = 1;
  pick_cup->failure = "EXECUTION_FAILED";
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  EXPECT_FALSE(result.get().result->can_resume); // r never restarts PICK_CUP with the cup up.
  EXPECT_EQ(pick_cup->runs, 1);
  EXPECT_EQ(handover_cup->runs, 0);
}

std::shared_ptr<Pick::Feedback> pick_feedback(
    const std::string & phase, std::vector<std::string> names = {}, std::vector<double> ends = {}) {
  auto feedback = std::make_shared<Pick::Feedback>();
  feedback->phase = phase;
  feedback->end_joint_names = names;
  feedback->end_positions = ends;
  return feedback;
}

using Report = msg::DemoStepStatus;

TEST(StepProgressTest, KeepsShortStepsAcrossPublicationGapsAndResetsOnRetry) {
  StepProgress steps("HANDOVER");
  steps.observe("face_each_other");
  steps.observe("BETWEEN_STEPS", "open_approach"); // blended first two steps
  steps.observe("receiver_close");
  steps.observe("giver_release", "receiver_close");
  ASSERT_EQ(steps.steps().size(), 5u);
  for (int i = 0; i < 3; ++i) EXPECT_EQ(steps.steps()[i].state, Report::COMPLETED);
  EXPECT_EQ(steps.steps()[3].state, Report::RUNNING);
  EXPECT_EQ(steps.steps()[4].state, Report::PENDING);
  steps = StepProgress("HANDOVER");
  steps.observe("receiver_close");
  EXPECT_EQ(steps.steps()[0].state, Report::PENDING);
  EXPECT_EQ(steps.steps()[1].state, Report::PENDING);
  EXPECT_EQ(steps.steps()[2].state, Report::RUNNING);
}

TEST(StepProgressTest, AlreadyOpenGrippersStaySkippedAfterSuccessfulNoOp) {
  StepProgress pose("INITIALIZE_ROBOT");
  for (const auto * name : {"open_left", "open_right"}) {
    pose.observe(name);
    pose.skip(name);
    pose.observe("BETWEEN_STEPS", name);
  }
  pose.observe("observe_robot", "open_right");
  ASSERT_EQ(pose.steps().size(), 3u);
  EXPECT_EQ(pose.steps()[0].state, Report::SKIPPED);
  EXPECT_EQ(pose.steps()[1].state, Report::SKIPPED);
  EXPECT_EQ(pose.steps()[2].state, Report::RUNNING);
  StepProgress back("HANDOVER_CUP_BACK");
  back.observe("CUP_HANDOVER_TRANSFER");
  back.skip("receiver_open");
  back.observe("CUP_CONTACT_SCENE", "receiver_open");
  EXPECT_EQ(back.steps()[0].state, Report::SKIPPED);
  EXPECT_EQ(back.steps()[1].state, Report::RUNNING);
}

TEST(StepProgressTest, ScenePreparationBeforeTheCupViewDoesNotAdvanceTheArm) {
  StepProgress approach("APPROACH_CUP");
  for (const auto * name : {"FIND_CUP", "PREPARE_SCENE", "MOVE_TO_CUP_VIEW", "VIEW_CUP", "PREPARE_SCENE"}) {
    approach.observe(name);
    EXPECT_EQ(approach.steps()[0].state, Report::RUNNING);
    EXPECT_EQ(approach.steps()[1].state, Report::PENDING);
  }
  approach.observe("MOVE_TO_OBSERVE");
  EXPECT_EQ(approach.steps()[0].state, Report::COMPLETED);
  EXPECT_EQ(approach.steps()[1].state, Report::RUNNING);
}

TEST(StepProgressTest, PreservesTheCupApproachAndSeparatesUnrequestedCorrections) {
  StepProgress steps("REFINE_CUP", StepProgress::Entry::AfterApproach);
  steps.skip("find_rim");
  steps.skip("correct_center");
  steps.observe("FIND_WRIST_RIM"); // module's initial phase even when disabled
  steps.observe("OPEN_GRIPPER");
  ASSERT_EQ(steps.steps().size(), 5u);
  EXPECT_EQ(steps.steps()[0].state, Report::COMPLETED);
  EXPECT_EQ(steps.steps()[1].state, Report::COMPLETED);
  EXPECT_EQ(steps.steps()[2].state, Report::SKIPPED);
  EXPECT_EQ(steps.steps()[3].state, Report::SKIPPED);
  EXPECT_EQ(steps.steps()[4].state, Report::RUNNING);
  StepProgress standalone("REFINE_CUP", StepProgress::Entry::Standalone);
  standalone.observe("FIND_WRIST_RIM");
  standalone.observe("CORRECT_TO_CUP_CENTER");
  ASSERT_EQ(standalone.steps().size(), 3u);
  EXPECT_EQ(standalone.steps()[0].state, Report::COMPLETED);
  EXPECT_EQ(standalone.steps()[1].state, Report::RUNNING);
}

TEST(StepProgressTest, ReportsTransferredWorkAndOptionalShakeWithoutInventingCompletions) {
  StepProgress steps("HANDOVER_CUP", StepProgress::Entry::AfterInsert);
  steps.observe("CUP_HANDOVER_TRANSFER");
  steps.observe("CUP_HANDOVER_GRASP");
  steps.observe("receiver_close");
  ASSERT_EQ(steps.steps().size(), 5u);
  EXPECT_EQ(steps.steps()[0].state, Report::COMPLETED);
  EXPECT_EQ(steps.steps()[1].state, Report::COMPLETED);
  EXPECT_EQ(steps.steps()[2].state, Report::RUNNING);
  for (bool shake : {false, true}) {
    StepProgress pour("POUR_CUP");
    pour.observe("pour_hold");
    if (shake) pour.observe("pour_shake");
    pour.observe("pour_return_line");
    ASSERT_EQ(pour.steps().size(), 6u);
    EXPECT_EQ(pour.steps()[4].state, shake ? Report::COMPLETED : Report::SKIPPED);
    EXPECT_EQ(pour.steps().back().state, Report::RUNNING);
  }
}

TEST(StepProgressTest, RestartsCupPickOnRecoveryAndRejectsUnknownPhases) {
  StepProgress steps("PICK_CUP");
  for (const auto * phase : {"PICK_OPEN", "PICK_OBSERVE", "PICK_CONTINUOUS", "PICK_CLOSE"})
    steps.observe(phase);
  steps.observe("PICK_RECOVER_OPEN", "PICK_CLOSE");
  for (const auto & step : steps.steps()) EXPECT_EQ(step.state, Report::PENDING);
  steps.observe("PICK_OPEN");
  EXPECT_EQ(steps.steps().front().state, Report::RUNNING);
  StepProgress pick("PICK_DYNAMIXEL");
  pick.observe("APPROACH_BROKEN/2");
  for (const auto & step : pick.steps()) EXPECT_EQ(step.state, Report::PENDING);
  EXPECT_TRUE(StepProgress("UNKNOWN").steps().empty());
}

TEST(StepProgressTest, PickMilestonesSurviveAnEarlyFeedbackRaceAndReselection) {
  StepProgress pick("PICK_DYNAMIXEL");
  pick.observe("PICK_PLAN");
  ASSERT_EQ(pick.steps().size(), 6u);
  EXPECT_EQ(pick.steps()[0].state, Report::COMPLETED);
  EXPECT_EQ(pick.steps()[1].state, Report::RUNNING);
  pick.observe("PICK_RESELECT");
  EXPECT_EQ(pick.steps()[0].state, Report::RUNNING);
  EXPECT_EQ(pick.steps()[1].state, Report::PENDING);
  pick.observe("PICK_HOLD");
  EXPECT_EQ(pick.steps()[0].state, Report::COMPLETED);
  EXPECT_EQ(pick.steps()[1].state, Report::COMPLETED);
  EXPECT_EQ(pick.steps()[2].state, Report::PENDING);
  pick = StepProgress("PICK_DYNAMIXEL");
  pick.observe("APPROACH_1/2", {}, true);
  EXPECT_EQ(pick.steps()[0].state, Report::COMPLETED);
  EXPECT_EQ(pick.steps()[1].state, Report::COMPLETED);
  EXPECT_EQ(pick.steps()[2].state, Report::RUNNING);
  EXPECT_EQ(pick.steps()[3].state, Report::RUNNING);
}

TEST_F(DemoTest, PickStatusCarriesMergedGripperAndAllPriorStepsInOneMessage) {
  stall_pick = true;
  auto goal = send("pick"); ASSERT_TRUE(goal);
  ASSERT_TRUE(stalled_pick());
  const auto request = TaskManagerTestAccess::current(*manager);
  for (const auto * phase : {"PICK_OBSERVE", "PICK_PLAN"})
    TaskManagerTestAccess::feedback(*manager, request, pick_feedback(phase));
  TaskManagerTestAccess::feedback(*manager, request,
      pick_feedback("APPROACH_1/2", {"right_joint", "right_grip"}, {.2, .1}));
  TaskManagerTestAccess::feedback(*manager, request, pick_feedback("APPROACH_1/2"));
  const auto merged = TaskManagerTestAccess::progress(*manager);
  ASSERT_EQ(merged.steps.size(), 6u);
  EXPECT_EQ(merged.stage, "PICK_DYNAMIXEL");
  EXPECT_EQ(merged.steps[0].state, Report::COMPLETED);
  EXPECT_EQ(merged.steps[1].state, Report::COMPLETED);
  EXPECT_EQ(merged.steps[2].state, Report::RUNNING);
  EXPECT_EQ(merged.steps[3].state, Report::RUNNING);
  TaskManagerTestAccess::feedback(*manager, request, pick_feedback("APPROACH_2/2"));
  EXPECT_EQ(request->steps.steps()[2].state, Report::COMPLETED);
  TaskManagerTestAccess::feedback(*manager, request, pick_feedback("CLOSE"));
  msg::DemoStatus::ConstSharedPtr latest;
  auto sub = node->create_subscription<msg::DemoStatus>("/demo_task_test/status",
      rclcpp::QoS(1).transient_local(),
      [&](msg::DemoStatus::ConstSharedPtr s) { latest = s; });
  TaskManagerTestAccess::published(*manager, 1000ms);
  for (int i = 0; i < 500 && (!latest || latest->steps.size() < 5 ||
      latest->steps[4].state != Report::RUNNING); ++i) pump();
  ASSERT_TRUE(latest);
  ASSERT_EQ(latest->steps.size(), 6u);
  for (int i = 0; i < 4; ++i) EXPECT_EQ(latest->steps[i].state, Report::COMPLETED);
  EXPECT_EQ(latest->steps[4].state, Report::RUNNING);
  auto picked = std::make_shared<Pick::Result>();
  picked->success = picked->stop_confirmed = true;
  pending_pick->succeed(picked);
  pending_pick.reset();
  auto result = client->async_get_result(goal); wait(result);
  for (int i = 0; i < 500 && latest->task_state != "SUCCEEDED"; ++i) pump();
  EXPECT_EQ(latest->task_state, "SUCCEEDED");
  EXPECT_TRUE(latest->steps.empty());
  EXPECT_TRUE(latest->stage.empty());
}

TEST_F(DemoTest, LiftFeedbackPreparesTheHandoverFirstBundleOnce) {
  stall_pick = true;
  auto goal = send(); ASSERT_TRUE(goal);
  ASSERT_TRUE(stalled_pick());
  const auto current = TaskManagerTestAccess::current(*manager);
  TaskManagerTestAccess::feedback(*manager, current, pick_feedback("LIFT")); // No planned end.
  TaskManagerTestAccess::feedback(*manager, current,
      pick_feedback("APPROACH_1/1", {"right_joint"}, {.2}));
  EXPECT_TRUE(executor.prepared.empty());
  for (int i = 0; i < 2; ++i) {
    TaskManagerTestAccess::feedback(*manager, current,
        pick_feedback("LIFT", {"right_joint"}, {.3}));
  }
  ASSERT_EQ(executor.prepared.size(), 1u);
  EXPECT_EQ(executor.prepared[0], (std::vector<std::string>{"handover_test"}));
  EXPECT_EQ(executor.prepared_starts[0], (std::map<std::string, double>{{"right_joint", .3}}));
  stall_pick = false;
  ++cell_picks; // This stalled pick took the cell.
  auto picked = std::make_shared<Pick::Result>();
  picked->success = picked->stop_confirmed = true;
  pending_pick->succeed(picked);
  pending_pick.reset();
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(executor.prepared.size(), 1u);
  EXPECT_EQ(executor.executed,
      (std::vector<std::string>{"initial_test", "handover_test", "initial_test"}));
}

TEST_F(DemoTest, PickOnlyNeverPreparesTheHandover) {
  stall_pick = true;
  auto goal = send("pick"); ASSERT_TRUE(goal);
  ASSERT_TRUE(stalled_pick());
  TaskManagerTestAccess::feedback(*manager, TaskManagerTestAccess::current(*manager),
      pick_feedback("LIFT", {"right_joint"}, {.3}));
  EXPECT_TRUE(executor.prepared.empty());
  auto picked = std::make_shared<Pick::Result>();
  picked->success = picked->stop_confirmed = true;
  pending_pick->succeed(picked);
  pending_pick.reset();
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_TRUE(executor.prepared.empty());
}

TEST_F(DemoTest, FailedPickAfterLiftDiscardsThePreparedHandover) {
  stall_pick = true;
  auto goal = send(); ASSERT_TRUE(goal);
  ASSERT_TRUE(stalled_pick());
  TaskManagerTestAccess::feedback(*manager, TaskManagerTestAccess::current(*manager),
      pick_feedback("LIFT", {"right_joint"}, {.3}));
  ASSERT_EQ(executor.prepared.size(), 1u);
  const int discards = executor.discards;
  auto failed = std::make_shared<Pick::Result>();
  failed->stop_confirmed = failed->retryable = true; // Retried: the demo goes on, no finish.
  failed->error_code = "OBJECT_NOT_FOUND";
  pending_pick->abort(failed);
  pending_pick.reset();
  for (int i = 0; i < 500 && picks < 2; ++i) pump();
  EXPECT_EQ(picks, 2);
  EXPECT_EQ(executor.discards, discards + 1);
  EXPECT_EQ(executor.prepared.size(), 1u);
  auto cancel = client->async_cancel_goal(goal); wait(cancel);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
}

TEST_F(DemoTest, PourFailureStopsWithoutResumeHandoverBackOrReturn) {
  pour->failures = 1;
  pour->failure = "EXECUTION_FAILED";
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  EXPECT_FALSE(result.get().result->can_resume);
  EXPECT_EQ(result.get().result->last_completed_stage, "HANDOVER_CUP");
  EXPECT_EQ(pour->runs, 1);
  EXPECT_EQ(handover_back->runs, 0);
  EXPECT_EQ(place->runs, 0);
  EXPECT_EQ(executor.executed, (std::vector<std::string>{"initial_test", "handover_test"}));
}

TEST_F(DemoTest, PlaceFailureNeverReturnsToInitialWithTheCup) {
  place->failures = 1;
  place->failure = "PLANNING_FAILED";
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  EXPECT_EQ(result.get().result->last_completed_stage, "HANDOVER_CUP_BACK");
  EXPECT_EQ(place->runs, 1); // Not retried: the left hand holds the cup.
  EXPECT_EQ(executor.executed, (std::vector<std::string>{"initial_test", "handover_test"}));
}

TEST_F(DemoTest, FailedRefinementNeverStartsReturnToInitial) {
  refine->failures = 1;
  refine->failure = "EXECUTION_FAILED";
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  EXPECT_EQ(result.get().result->last_completed_stage, "APPROACH_CUP");
  EXPECT_EQ(executor.executed, (std::vector<std::string>{"initial_test", "handover_test"}));
}

TEST_F(DemoTest, CupPickCanBeCancelledWithoutRepeatingRelease) {
  pick_cup->stall = true;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 1000 && pick_cup->runs == 0; ++i) pump();
  ASSERT_EQ(pick_cup->runs, 1);
  auto cancel = client->async_cancel_goal(goal); wait(cancel);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(picks, 2); // Cell and empty-basket check.
  EXPECT_EQ(refine->runs, 1);
  EXPECT_EQ(executor.executed.size(), 2u);
  EXPECT_TRUE(manager->can_shutdown());
}
TEST_F(DemoTest, ExecutionFailureDoesNotReplayPickOrRelease) {
  pick_failures = 5; moved_failure = true;
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->can_resume);
  EXPECT_EQ(picks, 1);
  EXPECT_EQ(executor.executed, (std::vector<std::string>{"initial_test"}));
  EXPECT_EQ(refine->runs, 0);
}
TEST_F(DemoTest, CancellationWaitsForBackendAndBlocksOtherGoals) {
  stall_pick = true;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 500 && !pending_pick; ++i) pump();
  ASSERT_TRUE(pending_pick);
  EXPECT_FALSE(send());
  auto manual = rclcpp_action::create_client<action::Handover>(node, "/handover");
  action::Handover::Goal manual_goal;
  manual_goal.direction = "right_to_left";
  auto rejected = manual->async_send_goal(manual_goal); wait(rejected);
  EXPECT_FALSE(rejected.get());
  auto cup_client = rclcpp_action::create_client<action::ApproachCup>(node, "/approach_cup");
  action::ApproachCup::Goal cup_goal;
  cup_goal.arm = "left"; cup_goal.cup_id = "cup"; cup_goal.execute = true;
  auto cup_rejected = cup_client->async_send_goal(cup_goal); wait(cup_rejected);
  EXPECT_FALSE(cup_rejected.get());
  EXPECT_TRUE(head.in_flight); // look_right never finishes.
  auto cancel = client->async_cancel_goal(goal); wait(cancel);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(executor.executed, (std::vector<std::string>{"initial_test"}));
  EXPECT_FALSE(head.in_flight); // Cancel requested; its result is not awaited.
  EXPECT_TRUE(manager->can_shutdown());
}
TEST_F(DemoTest, UnknownStopLatchesFault) {
  uncertain_stop = true;
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().result->error_code, "STOP_UNCONFIRMED");
  EXPECT_FALSE(send());
  EXPECT_EQ(executor.executed, (std::vector<std::string>{"initial_test"}));
}
TEST_F(DemoTest, InitializationFailureNeverStartsPick) {
  executor.rejected_step = "initial_test";
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  EXPECT_EQ(picks, 0);
  EXPECT_EQ(approach->runs, 0);
}
TEST_F(DemoTest, InitializationCanBeCancelledBeforeAnyPick) {
  executor.stall = true;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 50 && executor.executed.empty(); ++i) pump();
  ASSERT_FALSE(executor.executed.empty());
  auto cancel = client->async_cancel_goal(goal); wait(cancel);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(picks, 0);
  EXPECT_TRUE(manager->can_shutdown());
}
TEST(DemoRecovery, DoesNotRetryReleaseOrArbitraryExecutionFailures) {
  EXPECT_FALSE(demo_can_retry("HANDOVER", "EXECUTION_FAILED"));
  EXPECT_FALSE(demo_can_retry("REFINE_CUP", "EXECUTION_FAILED"));
  EXPECT_TRUE(demo_can_retry("REFINE_CUP", "WRIST_NOT_READY"));
  EXPECT_TRUE(demo_can_retry("PICK_CUP", "CUP_NOT_FOUND"));
  EXPECT_FALSE(demo_can_retry("PICK_CUP", "SCENE_UNAVAILABLE"));
  EXPECT_FALSE(demo_can_retry("PICK_CUP", "EXECUTION_FAILED"));
  EXPECT_FALSE(demo_can_retry("PICK_CUP", "CUP_GRASP_EMPTY"));
  EXPECT_TRUE(demo_operator_only("PICK_CUP", "CUP_GRASP_EMPTY"));
  EXPECT_FALSE(demo_operator_only("PICK_CUP", "CUP_NOT_FOUND"));
  for (const std::string stage : {"HANDOVER_CUP", "POUR_CUP", "HANDOVER_CUP_BACK", "PLACE_CUP"}) {
    EXPECT_FALSE(demo_can_retry(stage, "PLANNING_FAILED")) << stage;
    EXPECT_FALSE(demo_can_retry(stage, "EXECUTION_FAILED")) << stage;
  }
}
} // namespace
} // namespace demo_1f

namespace demo_1f {
namespace {
TEST_F(DemoTest, NewStartAndInitialAllowedAfterCompletedPickFailure) {
  pick_failures = 1;
  moved_failure = true;
  auto goal = send("pick"); ASSERT_TRUE(goal);
  auto failed = client->async_get_result(goal); wait(failed);
  ASSERT_FALSE(failed.get().result->success);
  auto initial_goal = send("initial"); ASSERT_TRUE(initial_goal);
  auto initialized = client->async_get_result(initial_goal); wait(initialized);
  ASSERT_TRUE(initialized.get().result->success);
  auto start_goal = send(); ASSERT_TRUE(start_goal);
  auto finished = client->async_get_result(start_goal); wait(finished);
  EXPECT_TRUE(finished.get().result->success);
}

// Same fixture with demo.max_cell_rounds = 2.
class DemoRoundLimitTest : public DemoTest {
protected:
  void SetUp() override {
    max_rounds = 2;
    DemoTest::SetUp();
  }
};

long handovers(const Executor & executor) {
  return std::count(executor.executed.begin(), executor.executed.end(), "handover_test");
}

TEST_F(DemoTest, TwoCellRoundsThenCupSectionOnce) {
  cells = 2;
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(picks, 3);
  EXPECT_EQ(executor.executed, (std::vector<std::string>{
      "initial_test", "handover_test", "handover_test", "initial_test"}));
  EXPECT_EQ(approach->runs, 2);
  EXPECT_EQ(refine->runs, 2);
  for (const auto * cup : {pick_cup.get(), handover_cup.get(), pour.get(), handover_back.get(),
           place.get()}) {
    EXPECT_EQ(cup->runs, 1);
  }
  EXPECT_EQ(result.get().result->last_completed_stage, "RETURN_INITIAL");
}

TEST_F(DemoTest, EmptyBasketAtFirstPickGoesStraightToCupSection) {
  cells = 0;
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(picks, 1);
  EXPECT_EQ(executor.executed, (std::vector<std::string>{"initial_test", "initial_test"}));
  EXPECT_EQ(approach->runs, 0);
  EXPECT_EQ(refine->runs, 0);
  EXPECT_EQ(pick_cup->runs, 1);
  EXPECT_EQ(place->runs, 1);
  EXPECT_EQ(result.get().result->last_completed_stage, "RETURN_INITIAL");
}

// Without a left side return (left_supported false) every cycle ends with RETURN_INITIAL.
TEST_F(DemoTest, LoopSkipsInitialPoseAfterFirstCycleAndStopsAfterRequestedCycle) {
  cells = 1;
  bool stop_sent = false;
  // Pouring refills the basket; the second pour waits until the stop request was answered.
  pour->may_finish = [this, &stop_sent]() { cell_picks = 0; return pour->runs < 2 || stop_sent; };
  auto stop = node->create_client<std_srvs::srv::Trigger>("~/stop_after_cycle");
  ASSERT_TRUE(stop->wait_for_service(2s));
  auto refused = stop->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  wait(refused.future);
  EXPECT_FALSE(refused.future.get()->success); // No loop running.
  auto goal = send("loop"); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal);
  const auto end = std::chrono::steady_clock::now() + 5s;
  while (pour->runs < 2 && std::chrono::steady_clock::now() < end) pump();
  ASSERT_EQ(pour->runs, 2);
  auto accepted = stop->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  wait(accepted.future);
  EXPECT_TRUE(accepted.future.get()->success);
  stop_sent = true;
  wait(result);
  ASSERT_TRUE(result.get().result->success);
  EXPECT_EQ(picks, 4); // Per cycle: one cell, then the empty basket.
  EXPECT_EQ(executor.executed, (std::vector<std::string>{
      "initial_test", "handover_test", "initial_test", "handover_test", "initial_test"}));
  EXPECT_EQ(refine->runs, 2);
  EXPECT_EQ(place->runs, 2);
  EXPECT_EQ(result.get().result->last_completed_stage, "RETURN_INITIAL");
}

TEST_F(DemoTest, LoopGoesFromPlaceToTheNextPickOnceThePlaceLeftReturnIsSent) {
  cells = 1;
  side.left_supported = true;
  bool stop_sent = false;
  pour->may_finish = [this, &stop_sent]() {
    cell_picks = 0; // Pouring refills the basket.
    if (pour->runs == 1) side.stall_left = true; // Cycle 1's place_left_return stays unsent.
    return pour->runs < 2 || stop_sent;
  };
  const auto pump_until = [this](const std::function<bool()> & done) {
    const auto end = std::chrono::steady_clock::now() + 5s;
    while (!done() && std::chrono::steady_clock::now() < end) pump();
    return done();
  };
  const auto place_returns = [this]() {
    return std::count(side.order.begin(), side.order.end(), "place_left_return");
  };
  auto stop = node->create_client<std_srvs::srv::Trigger>("~/stop_after_cycle");
  ASSERT_TRUE(stop->wait_for_service(2s));
  auto goal = send("loop"); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal);
  ASSERT_TRUE(pump_until([&]() { return place_returns() == 1; }));
  for (int i = 0; i < 30; ++i) pump();
  EXPECT_EQ(picks, 2); // The next pick waits until the left return was sent.
  side.state.motion_sent = true;
  ASSERT_TRUE(pump_until([&]() { return picks == 3; }));
  side.stall_left = false;
  ASSERT_TRUE(pump_until([&]() { return pour->runs == 2; }));
  auto accepted = stop->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  wait(accepted.future);
  EXPECT_TRUE(accepted.future.get()->success);
  stop_sent = true;
  wait(result);
  ASSERT_TRUE(result.get().result->success) << result.get().result->message;
  EXPECT_EQ(picks, 4);
  // Initial pose only at the start and at the requested stop; no RETURN_INITIAL between cycles.
  EXPECT_EQ(executor.executed, (std::vector<std::string>{
      "initial_test", "handover_test", "handover_test", "initial_test"}));
  EXPECT_EQ(place_returns(), 1); // The stopping cycle returns through RETURN_INITIAL.
  EXPECT_NE(result.get().result->message.find("after 2 cycle(s)"), std::string::npos);
}

TEST_F(DemoTest, LoopFallsBackToReturnInitialWhenThePlaceLeftReturnIsRefused) {
  cells = 1;
  side.left_supported = true;
  bool stop_sent = false;
  pour->may_finish = [this, &stop_sent]() {
    cell_picks = 0;
    if (pour->runs == 1) side.refuse_left = true; // Refused before motion after cycle 1's place.
    return pour->runs < 2 || stop_sent;
  };
  auto stop = node->create_client<std_srvs::srv::Trigger>("~/stop_after_cycle");
  ASSERT_TRUE(stop->wait_for_service(2s));
  auto goal = send("loop"); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal);
  const auto end = std::chrono::steady_clock::now() + 5s;
  while (pour->runs < 2 && std::chrono::steady_clock::now() < end) pump();
  ASSERT_EQ(pour->runs, 2);
  auto accepted = stop->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  wait(accepted.future);
  EXPECT_TRUE(accepted.future.get()->success);
  stop_sent = true;
  wait(result);
  ASSERT_TRUE(result.get().result->success) << result.get().result->message;
  EXPECT_EQ(picks, 4);
  EXPECT_EQ(executor.executed, (std::vector<std::string>{
      "initial_test", "handover_test", "initial_test", "handover_test", "initial_test"}));
  EXPECT_EQ(std::count(side.order.begin(), side.order.end(), "place_left_return"), 1);
  EXPECT_NE(result.get().result->message.find("after 2 cycle(s)"), std::string::npos);
}

TEST_F(DemoTest, EmptyPickWithoutBasketViewRetriesThenStopsBeforeCupSection) {
  cells = 0;
  basket_seen = false;
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  EXPECT_EQ(result.get().result->error_code, "BASKET_UNKNOWN");
  EXPECT_TRUE(result.get().result->can_resume);
  EXPECT_EQ(picks, 3); // demo.max_retries = 2.
  EXPECT_EQ(pick_cup->runs, 0);
  EXPECT_EQ(executor.executed, (std::vector<std::string>{"initial_test"}));
}

TEST_F(DemoTest, EmptyPickWithStaleBasketViewStopsBeforeCupSection) {
  cells = 0;
  basket_age = 10; // Over the 5 s demo.basket_empty_max_age default.
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().result->error_code, "BASKET_UNKNOWN");
  EXPECT_TRUE(result.get().result->can_resume);
  EXPECT_EQ(picks, 3);
  EXPECT_EQ(pick_cup->runs, 0);
}

TEST_F(DemoTest, PickOnlyEmptyBasketFailsWithItsCode) {
  cells = 0;
  auto goal = send("pick"); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  EXPECT_EQ(result.get().result->error_code, "BASKET_EMPTY");
  EXPECT_FALSE(result.get().result->can_resume);
  EXPECT_EQ(picks, 1);
  EXPECT_EQ(pick_cup->runs, 0);
}

TEST_F(DemoTest, MovedPickFailureInSecondRoundStopsWithoutRepeating) {
  cells = 3;
  moved_failure_at = 2;
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  EXPECT_FALSE(result.get().result->can_resume);
  EXPECT_EQ(result.get().result->last_completed_stage, "REFINE_CUP");
  EXPECT_EQ(picks, 2);
  EXPECT_EQ(handovers(executor), 1);
  EXPECT_EQ(refine->runs, 1);
  EXPECT_EQ(pick_cup->runs, 0);
}

TEST_F(DemoRoundLimitTest, RoundLimitStopsResumableAndResumeCountsAgain) {
  cells = 3;
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  EXPECT_EQ(result.get().result->error_code, "CELL_ROUND_LIMIT");
  EXPECT_TRUE(result.get().result->can_resume);
  EXPECT_EQ(result.get().result->last_completed_stage, "REFINE_CUP");
  EXPECT_EQ(picks, 2);
  EXPECT_EQ(refine->runs, 2);
  EXPECT_EQ(pick_cup->runs, 0);
  auto resumed = send("resume"); ASSERT_TRUE(resumed);
  auto finished = client->async_get_result(resumed); wait(finished);
  EXPECT_TRUE(finished.get().result->success); // Round 3 is the first of the new count.
  EXPECT_EQ(picks, 4);
  EXPECT_EQ(refine->runs, 3);
  EXPECT_EQ(pick_cup->runs, 1);
}

TEST_F(DemoTest, CancelInSecondRoundDoesNotRepeatTheFinishedRound) {
  cells = 2;
  stall_pick_at = 2;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 500 && !pending_pick; ++i) pump();
  ASSERT_TRUE(pending_pick);
  auto cancel = client->async_cancel_goal(goal); wait(cancel);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(picks, 2);
  EXPECT_EQ(handovers(executor), 1);
  EXPECT_EQ(approach->runs, 1);
  EXPECT_EQ(refine->runs, 1);
  EXPECT_EQ(pick_cup->runs, 0);
  EXPECT_TRUE(manager->can_shutdown());
}

TEST_F(DemoTest, ResumeAfterSecondRoundFailureContinuesWithoutRepicking) {
  cells = 2;
  approach->first_failure = 2; // Second round's approach fails past demo.max_retries.
  approach->failures = 3;
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  ASSERT_TRUE(result.get().result->can_resume);
  EXPECT_EQ(result.get().result->last_completed_stage, "HANDOVER");
  EXPECT_EQ(picks, 2);
  EXPECT_EQ(handovers(executor), 2);
  auto resumed = send("resume"); ASSERT_TRUE(resumed);
  auto finished = client->async_get_result(resumed); wait(finished);
  EXPECT_TRUE(finished.get().result->success);
  EXPECT_EQ(picks, 3); // Only the empty-basket check.
  EXPECT_EQ(handovers(executor), 2);
  EXPECT_EQ(approach->runs, 5);
  EXPECT_EQ(refine->runs, 2);
  EXPECT_EQ(pick_cup->runs, 1);
}

// demo.prepare_pick_during_refine on; REFINE_CUP ends only after its early pick request arrived.
class DemoPrepareTest : public DemoTest {
protected:
  void SetUp() override {
    prepare = true;
    initial_target = 0; // The right arm reports the initial pose.
    DemoTest::SetUp();
    refine->may_finish = [this] { return early_picks >= refine->runs; };
  }
};

TEST_F(DemoPrepareTest, PickRequestedDuringRefineMovesOnlyAfterReleaseAndEarlyEmptyIsUsed) {
  cells = 2;
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  // Round 2's pick holds until PICK_DYNAMIXEL releases it; round 3's finds the basket empty early.
  EXPECT_EQ(events, (std::vector<std::string>{
      "pick", "held_pick_during_refine", "release", "early_result_during_refine"}));
  EXPECT_EQ(picks, 3);
  EXPECT_EQ(handovers(executor), 2);
  EXPECT_EQ(refine->runs, 2);
  EXPECT_EQ(pick_cup->runs, 1);
  EXPECT_EQ(result.get().result->last_completed_stage, "RETURN_INITIAL");
}

TEST_F(DemoPrepareTest, LoopPreparesTheNextCyclePickDuringPlace) {
  cells = 1;
  side.left_supported = true;
  bool stop_sent = false;
  pour->may_finish = [this, &stop_sent]() { cell_picks = 0; return pour->runs < 2 || stop_sent; };
  auto stop = node->create_client<std_srvs::srv::Trigger>("~/stop_after_cycle");
  ASSERT_TRUE(stop->wait_for_service(2s));
  auto goal = send("loop"); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal);
  const auto end = std::chrono::steady_clock::now() + 5s;
  while (pour->runs < 2 && std::chrono::steady_clock::now() < end) pump();
  ASSERT_EQ(pour->runs, 2);
  auto accepted = stop->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  wait(accepted.future);
  stop_sent = true;
  wait(result);
  ASSERT_TRUE(result.get().result->success) << result.get().result->message;
  // Early picks: cycle 1 REFINE (empty), cycle 1 PLACE (held, then released), cycle 2 REFINE.
  EXPECT_EQ(early_picks, 3);
  EXPECT_EQ(std::count(events.begin(), events.end(), "held_pick"), 1);
  EXPECT_EQ(picks, 4);
}

TEST_F(DemoPrepareTest, RefineFailureCancelsHeldPickAndWaitsForItsResult) {
  cells = 2;
  manual_cancel = true;
  refine->failures = 1;
  refine->failure = "EXECUTION_FAILED"; // Not retryable.
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal);
  for (int i = 0; i < 1000 && !(held_pick && held_pick->is_canceling()); ++i) pump();
  ASSERT_TRUE(held_pick && held_pick->is_canceling());
  for (int i = 0; i < 50; ++i) pump();
  EXPECT_NE(result.wait_for(0s), std::future_status::ready); // No demo result before the pick's.
  EXPECT_FALSE(manager->can_shutdown());
  finish_held_cancel();
  wait(result);
  EXPECT_FALSE(result.get().result->success);
  EXPECT_EQ(result.get().result->error_code, "EXECUTION_FAILED");
  EXPECT_EQ(events, (std::vector<std::string>{"pick", "held_pick_during_refine"}));
  EXPECT_EQ(handovers(executor), 1);
  EXPECT_TRUE(manager->can_shutdown());
}

TEST_F(DemoPrepareTest, RefusedReleaseCancelsThePickBeforeAnyMotion) {
  cells = 3;
  refuse_release = true;
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  EXPECT_EQ(result.get().result->error_code, "PICK_RELEASE_FAILED");
  EXPECT_EQ(events, (std::vector<std::string>{"pick", "held_pick_during_refine", "release"}));
  EXPECT_EQ(handovers(executor), 1);
  EXPECT_TRUE(manager->can_shutdown());
}

TEST_F(DemoTest, WithoutPrepareEveryPickStartsAtItsOwnStage) {
  cells = 2;
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(events, (std::vector<std::string>{"pick", "pick", "pick"}));
  EXPECT_EQ(early_picks, 0);
}

TEST_F(DemoTest, RetiredFeedbackAndResultCannotChangeCurrentPick) {
  auto first = send("pick"); ASSERT_TRUE(first);
  auto first_result = client->async_get_result(first); wait(first_result);
  ASSERT_TRUE(first_result.get().result->success);
  const auto old = TaskManagerTestAccess::current(*manager);
  ASSERT_TRUE(old && old->result);
  const auto old_result = old->result;
  stall_pick = true;
  auto second = send("pick"); ASSERT_TRUE(second);
  for (int i = 0; i < 500; ++i) {
    const auto request = TaskManagerTestAccess::current(*manager);
    if (pending_pick && request && request->handle) break;
    pump();
  }
  ASSERT_TRUE(pending_pick);
  const auto current = TaskManagerTestAccess::current(*manager);
  ASSERT_TRUE(current && current->handle);
  EXPECT_NE(old->id.run, current->id.run);
  EXPECT_NE(old->id.request, current->id.request);
  const auto current_handle = current->handle;
  const auto current_phase = current->phase;
  const auto current_detail = TaskManagerTestAccess::detail(*manager);
  auto feedback = std::make_shared<Pick::Feedback>();
  feedback->phase = "PICK_HOLD";
  feedback->detail = "Retired request feedback";
  TaskManagerTestAccess::feedback(*manager, old, feedback);
  rclcpp_action::ClientGoalHandle<Pick>::WrappedResult duplicate;
  duplicate.code = rclcpp_action::ResultCode::ABORTED;
  duplicate.result = std::make_shared<Pick::Result>();
  duplicate.result->error_code = "STALE_RESULT";
  TaskManagerTestAccess::result(*manager, old, duplicate);
  EXPECT_EQ(old->result, old_result);
  EXPECT_EQ(TaskManagerTestAccess::current(*manager), current);
  EXPECT_EQ(current->handle, current_handle);
  EXPECT_EQ(current->phase, current_phase);
  EXPECT_EQ(TaskManagerTestAccess::detail(*manager), current_detail);
  EXPECT_FALSE(current->result);
  EXPECT_FALSE(current->holding);
  EXPECT_FALSE(current->cancel_wanted);
  EXPECT_FALSE(manager->demo_faulted());
  auto cancel = client->async_cancel_goal(second); wait(cancel);
  auto finished = client->async_get_result(second); wait(finished);
  EXPECT_EQ(finished.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(picks, 2);
}

class DemoLateAcceptanceTest : public DemoTest {
protected:
  void SetUp() override {
    separate_backend = true;
    run_backend = false;
    stall_pick = true;
    DemoTest::SetUp();
  }
};

TEST_F(DemoLateAcceptanceTest, CancellationBeforeAcceptanceCancelsThatGoalAndWaitsForItsResult) {
  auto goal = send("pick"); ASSERT_TRUE(goal);
  for (int i = 0; i < 500 && !TaskManagerTestAccess::current(*manager); ++i) pump();
  const auto request = TaskManagerTestAccess::current(*manager);
  ASSERT_TRUE(request);
  ASSERT_TRUE(request->pending);
  EXPECT_FALSE(request->handle);
  EXPECT_EQ(picks, 0);
  auto result = client->async_get_result(goal);
  auto cancel = client->async_cancel_goal(goal); wait(cancel);
  EXPECT_TRUE(request->cancel_wanted);
  EXPECT_FALSE(request->cancel_sent);
  EXPECT_FALSE(send("start"));
  EXPECT_FALSE(send("pick"));
  EXPECT_NE(result.wait_for(0s), std::future_status::ready);
  EXPECT_FALSE(manager->can_shutdown());
  run_backend = true;
  wait(result);
  ASSERT_EQ(accepted_pick_ids.size(), 1u);
  ASSERT_EQ(cancelled_pick_ids.size(), 1u);
  EXPECT_EQ(cancelled_pick_ids.front(), accepted_pick_ids.front());
  EXPECT_TRUE(request->cancel_sent);
  ASSERT_TRUE(request->result);
  EXPECT_TRUE(request->result->stop_confirmed);
  EXPECT_FALSE(request->handle);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(picks, 1);
  EXPECT_FALSE(manager->demo_faulted());
  EXPECT_TRUE(manager->can_shutdown());
}

TEST_F(DemoTest, UnconfirmedCancelledRequestBlocksNewDemoAndPick) {
  stall_pick = manual_cancel = true;
  auto goal = send("pick"); ASSERT_TRUE(goal);
  for (int i = 0; i < 500 && !pending_pick; ++i) pump();
  ASSERT_TRUE(pending_pick);
  const auto request = TaskManagerTestAccess::current(*manager);
  auto result = client->async_get_result(goal);
  auto cancel = client->async_cancel_goal(goal); wait(cancel);
  for (int i = 0; i < 500 && !pending_pick->is_canceling(); ++i) pump();
  ASSERT_TRUE(pending_pick->is_canceling());
  EXPECT_FALSE(send("start"));
  EXPECT_FALSE(send("pick"));
  EXPECT_EQ(TaskManagerTestAccess::current(*manager), request);
  EXPECT_NE(result.wait_for(0s), std::future_status::ready);
  auto stopped = std::make_shared<Pick::Result>();
  stopped->error_code = "STOP_UNCONFIRMED";
  stopped->stop_confirmed = false;
  pending_pick->canceled(stopped);
  pending_pick.reset();
  wait(result);
  EXPECT_TRUE(manager->demo_faulted());
  EXPECT_EQ(result.get().result->error_code, "STOP_UNCONFIRMED");
  EXPECT_FALSE(send("start"));
  EXPECT_FALSE(send("pick"));
  EXPECT_EQ(picks, 1);
  ASSERT_TRUE(request->result);
  EXPECT_FALSE(request->result->stop_confirmed);
}

TEST_F(DemoTest, RetryAndResumeNeverReusePickOrRunIdentities) {
  pick_failures = 1;
  auto goal = send("pick"); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  ASSERT_TRUE(result.get().result->success);
  ASSERT_EQ(observed_requests.size(), 2u);
  const auto first = observed_requests[0];
  const auto retry = observed_requests[1];
  EXPECT_EQ(first->id.run, retry->id.run);
  EXPECT_NE(first->id.request, retry->id.request);
  EXPECT_EQ(retry->id.run, TaskManagerTestAccess::run(*manager));
  auto resumed = send("resume"); ASSERT_TRUE(resumed);
  const auto resumed_run = TaskManagerTestAccess::run(*manager);
  EXPECT_NE(resumed_run, retry->id.run);
  auto finished = client->async_get_result(resumed); wait(finished);
  ASSERT_TRUE(finished.get().result->success);
  ASSERT_EQ(observed_requests.size(), 3u);
  EXPECT_EQ(observed_requests[2]->id.run, resumed_run);
  EXPECT_NE(observed_requests[2]->id.request, first->id.request);
  EXPECT_NE(observed_requests[2]->id.request, retry->id.request);
}

TEST_F(DemoPrepareTest, PreparedPickTakeoverRetainsContextAndIdentityWithoutResending) {
  cells = 2;
  refine->stall = true;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 1000 && !held_pick; ++i) pump();
  ASSERT_TRUE(held_pick);
  const auto prepared = TaskManagerTestAccess::current(*manager);
  ASSERT_TRUE(prepared);
  const auto id = prepared->id;
  EXPECT_TRUE(prepared->early);
  EXPECT_TRUE(prepared->hold_requested);
  EXPECT_FALSE(prepared->owned);
  EXPECT_FALSE(prepared->release_sent);
  EXPECT_EQ(picks, 2);
  for (const auto * phase : {"PICK_OBSERVE", "PICK_PLAN", "PICK_HOLD"})
    TaskManagerTestAccess::feedback(*manager, prepared, pick_feedback(phase));
  EXPECT_EQ(TaskManagerTestAccess::progress(*manager).stage, "REFINE_CUP");
  refine->stall = false;
  for (int i = 0; i < 500 && !prepared->owned; ++i) pump();
  ASSERT_TRUE(prepared->owned);
  const auto taken = TaskManagerTestAccess::progress(*manager);
  ASSERT_EQ(taken.steps.size(), 6u);
  EXPECT_EQ(taken.steps[0].state, Report::COMPLETED);
  EXPECT_EQ(taken.steps[1].state, Report::COMPLETED);
  EXPECT_EQ(TaskManagerTestAccess::current(*manager), prepared);
  EXPECT_TRUE(prepared->id == id);
  EXPECT_FALSE(prepared->early);
  EXPECT_EQ(picks, 2);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_TRUE(prepared->release_sent);
  EXPECT_EQ(early_picks, 2);
  EXPECT_EQ(picks, 3);
}

TEST_F(DemoPrepareTest, LateStopAfterPreparedCancelTimeoutCleansOnlyItsRetainedRequest) {
  cells = 2;
  manual_cancel = true;
  refine->failures = 1;
  refine->failure = "EXECUTION_FAILED";
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal);
  for (int i = 0; i < 1000 && !(held_pick && held_pick->is_canceling()); ++i) pump();
  ASSERT_TRUE(held_pick && held_pick->is_canceling());
  const auto request = TaskManagerTestAccess::current(*manager);
  ASSERT_TRUE(request && request->handle);
  const auto deadline = std::chrono::steady_clock::now() + 12s;
  while (result.wait_for(0s) != std::future_status::ready &&
      std::chrono::steady_clock::now() < deadline) pump();
  ASSERT_EQ(result.wait_for(0s), std::future_status::ready);
  EXPECT_EQ(result.get().result->error_code, "STOP_UNCONFIRMED");
  EXPECT_TRUE(manager->demo_faulted());
  EXPECT_FALSE(request->result);
  EXPECT_FALSE(send("start"));
  EXPECT_FALSE(send("pick"));
  finish_held_cancel();
  for (int i = 0; i < 500 && !request->result; ++i) pump();
  ASSERT_TRUE(request->result);
  EXPECT_TRUE(request->result->stop_confirmed);
  EXPECT_FALSE(request->handle);
  EXPECT_FALSE(request->pending);
  EXPECT_TRUE(manager->demo_faulted());
  EXPECT_FALSE(send("start"));
  EXPECT_FALSE(send("pick"));
  EXPECT_EQ(picks, 2);
}

class DemoDeferredReleaseTest : public DemoPrepareTest {
protected:
  void SetUp() override {
    defer_release_response = true;
    DemoPrepareTest::SetUp();
  }

  void check_retired_release(bool success) {
    cells = 2;
    auto goal = send(); ASSERT_TRUE(goal);
    for (int i = 0; i < 1000 && !delayed_release_header; ++i) pump();
    ASSERT_TRUE(delayed_release_header && delayed_release_response);
    ASSERT_EQ(observed_requests.size(), 2u);
    const auto old = observed_requests[1];
    for (int i = 0; i < 500 && !old->result; ++i) pump();
    ASSERT_TRUE(old->result && old->result->stop_confirmed);
    ASSERT_TRUE(old->release_sent);
    EXPECT_FALSE(old->release_response_received);
    auto cancel_old = client->async_cancel_goal(goal); wait(cancel_old);
    auto result = client->async_get_result(goal); wait(result);
    EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
    EXPECT_FALSE(send("start"));
    EXPECT_FALSE(send("pick"));
    EXPECT_FALSE(send("resume"));
    EXPECT_EQ(picks, 2);
    EXPECT_FALSE(manager->can_shutdown());
    delayed_release_response->success = success;
    delayed_release_response->message = "Retired release response";
    release_service->send_response(*delayed_release_header, *delayed_release_response);
    for (int i = 0; i < 500 && !old->release_response_received; ++i) pump();
    ASSERT_TRUE(old->release_response_received);
    ASSERT_TRUE(old->release_response);
    EXPECT_EQ(old->release_response->success, success);
    EXPECT_EQ(old->release_error.empty(), success);
    EXPECT_FALSE(manager->demo_faulted());
    EXPECT_TRUE(manager->can_shutdown());
    stall_pick = true;
    auto next = send("pick"); ASSERT_TRUE(next);
    for (int i = 0; i < 500; ++i) {
      const auto request = TaskManagerTestAccess::current(*manager);
      if (pending_pick && request && request->handle) break;
      pump();
    }
    ASSERT_TRUE(pending_pick);
    const auto current = TaskManagerTestAccess::current(*manager);
    ASSERT_TRUE(current && current->handle);
    const auto handle = current->handle;
    const auto phase = current->phase;
    const auto id = current->id;
    auto next_result = client->async_get_result(next);
    auto duplicate_release = std::make_shared<std_srvs::srv::Trigger::Response>();
    duplicate_release->success = !success;
    TaskManagerTestAccess::release(*manager, old, duplicate_release);
    auto feedback = std::make_shared<Pick::Feedback>();
    feedback->phase = "PICK_HOLD";
    TaskManagerTestAccess::feedback(*manager, old, feedback);
    rclcpp_action::ClientGoalHandle<Pick>::WrappedResult duplicate_result;
    duplicate_result.code = rclcpp_action::ResultCode::ABORTED;
    duplicate_result.result = std::make_shared<Pick::Result>();
    TaskManagerTestAccess::result(*manager, old, duplicate_result);
    EXPECT_EQ(old->release_response->success, success);
    EXPECT_EQ(TaskManagerTestAccess::current(*manager), current);
    EXPECT_TRUE(current->id == id);
    EXPECT_EQ(current->handle, handle);
    EXPECT_EQ(current->phase, phase);
    EXPECT_FALSE(current->result);
    EXPECT_FALSE(current->holding);
    EXPECT_TRUE(current->release_error.empty());
    EXPECT_FALSE(current->cancel_wanted);
    EXPECT_FALSE(current->cancel_sent);
    EXPECT_FALSE(manager->demo_faulted());
    EXPECT_NE(next_result.wait_for(0s), std::future_status::ready);
    auto cancel = client->async_cancel_goal(next); wait(cancel);
    wait(next_result);
    EXPECT_EQ(next_result.get().code, rclcpp_action::ResultCode::CANCELED);
    EXPECT_EQ(picks, 3);
  }
};

TEST_F(DemoDeferredReleaseTest, RetiredSuccessfulReleaseDoesNotCompleteCurrentPick) {
  check_retired_release(true);
}

TEST_F(DemoDeferredReleaseTest, RetiredRefusedReleaseDoesNotCancelCurrentPick) {
  check_retired_release(false);
}

TEST_F(DemoDeferredReleaseTest, CurrentReleaseRemainsMonitoredAfterActionResult) {
  cells = 2;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 1000 && !delayed_release_header; ++i) pump();
  ASSERT_TRUE(delayed_release_header && delayed_release_response);
  const auto request = TaskManagerTestAccess::current(*manager);
  ASSERT_TRUE(request && request->release_sent);
  // The next REFINE_CUP would skip its early pick, which this fixture's refine waits for.
  executor.stall = true;
  for (int i = 0; i < 500 && !request->result; ++i) pump();
  ASSERT_TRUE(request->result && request->result->stop_confirmed);
  for (int i = 0; i < 50; ++i) pump();
  EXPECT_EQ(TaskManagerTestAccess::current(*manager), request);
  EXPECT_FALSE(request->release_response_received);
  EXPECT_TRUE(request->release_future.valid());
  EXPECT_EQ(picks, 2);
  EXPECT_FALSE(send("pick"));
  release_service->send_response(*delayed_release_header, *delayed_release_response);
  for (int i = 0; i < 500 && !request->release_response_received; ++i) pump();
  ASSERT_TRUE(request->release_response_received);
  executor.stall = false;
  EXPECT_FALSE(request->release_timed_out);
  EXPECT_FALSE(manager->demo_faulted());
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(picks, 3);
}

class DemoDeferredProcessingTest : public DemoPrepareTest {
protected:
  void SetUp() override {
    defer_release_processing = true;
    DemoPrepareTest::SetUp();
  }
};

TEST_F(DemoDeferredProcessingTest, ActionCancellationCannotClearUnprocessedRelease) {
  cells = 2;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 1000 && !delayed_release_header; ++i) pump();
  ASSERT_TRUE(delayed_release_header);
  ASSERT_TRUE(held_pick);
  const auto request = TaskManagerTestAccess::current(*manager);
  ASSERT_TRUE(request && request->release_sent);
  EXPECT_EQ(releases_processed, 0);
  EXPECT_FALSE(request->result);
  auto cancel = client->async_cancel_goal(goal); wait(cancel);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  ASSERT_TRUE(request->result && request->result->stop_confirmed);
  EXPECT_FALSE(request->handle);
  EXPECT_FALSE(request->release_response_received);
  EXPECT_TRUE(request->release_future.valid());
  EXPECT_EQ(releases_processed, 0);
  EXPECT_FALSE(send("start"));
  EXPECT_FALSE(send("pick"));
  EXPECT_FALSE(send("resume"));
  EXPECT_FALSE(manager->demo_faulted());
  EXPECT_FALSE(manager->can_shutdown());
  EXPECT_EQ(picks, 2);
  process_release(delayed_release_header);
  for (int i = 0; i < 500 && !request->release_response_received; ++i) pump();
  ASSERT_TRUE(request->release_response_received);
  ASSERT_TRUE(request->release_response);
  EXPECT_FALSE(request->release_response->success);
  EXPECT_EQ(releases_processed, 1);
  EXPECT_FALSE(manager->demo_faulted());
  stall_pick = true;
  auto next = send("pick"); ASSERT_TRUE(next);
  for (int i = 0; i < 500 && !pending_pick; ++i) pump();
  ASSERT_TRUE(pending_pick);
  EXPECT_EQ(picks, 3);
  auto cancel_next = client->async_cancel_goal(next); wait(cancel_next);
  auto finished = client->async_get_result(next); wait(finished);
  EXPECT_EQ(finished.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(picks, 3);
}

TEST_F(DemoDeferredReleaseTest, ResultBeforeReleaseTimeoutStillLatchesFaultAndRetainsLateResponse) {
  cells = 2;
  refine->may_finish = [this] {
    return refine->runs > 1 || early_picks >= 1;
  };
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 1000 && !delayed_release_header; ++i) pump();
  ASSERT_TRUE(delayed_release_header && delayed_release_response);
  const auto request = TaskManagerTestAccess::current(*manager);
  ASSERT_TRUE(request);
  for (int i = 0; i < 500 && !request->result; ++i) pump();
  ASSERT_TRUE(request->result && request->result->stop_confirmed);
  const auto deadline = std::chrono::steady_clock::now() + 6s;
  while (!manager->demo_faulted() && std::chrono::steady_clock::now() < deadline) pump();
  ASSERT_TRUE(manager->demo_faulted());
  EXPECT_TRUE(request->release_timed_out);
  EXPECT_FALSE(request->release_response_received);
  EXPECT_TRUE(request->release_future.valid());
  EXPECT_EQ(request->release_error, "Pick release unanswered for 5 s");
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().result->error_code, "PICK_RELEASE_FAILED");
  EXPECT_FALSE(send("start"));
  EXPECT_FALSE(send("pick"));
  release_service->send_response(*delayed_release_header, *delayed_release_response);
  for (int i = 0; i < 500 && !request->release_response_received; ++i) pump();
  ASSERT_TRUE(request->release_response_received);
  EXPECT_TRUE(request->release_response->success);
  EXPECT_FALSE(request->release_future.valid());
  EXPECT_TRUE(request->release_timed_out);
  EXPECT_EQ(request->release_error, "Pick release unanswered for 5 s");
  EXPECT_TRUE(manager->demo_faulted());
  EXPECT_FALSE(send("start"));
  EXPECT_FALSE(send("pick"));
  EXPECT_FALSE(send("resume"));
  EXPECT_EQ(picks, 2);
}

TEST_F(DemoDeferredProcessingTest, TimeoutCancelsPickButDoesNotCancelRemoteReleaseProcessing) {
  cells = 2;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 1000 && !delayed_release_header; ++i) pump();
  ASSERT_TRUE(delayed_release_header && held_pick);
  const auto request = TaskManagerTestAccess::current(*manager);
  ASSERT_TRUE(request && request->handle);
  EXPECT_EQ(releases_processed, 0);
  const auto deadline = std::chrono::steady_clock::now() + 6s;
  while (!manager->demo_faulted() && std::chrono::steady_clock::now() < deadline) pump();
  ASSERT_TRUE(manager->demo_faulted());
  EXPECT_TRUE(request->cancel_wanted);
  EXPECT_TRUE(request->cancel_sent);
  EXPECT_TRUE(request->release_timed_out);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().result->error_code, "PICK_RELEASE_FAILED");
  ASSERT_TRUE(request->result && request->result->stop_confirmed);
  EXPECT_EQ(releases_processed, 0);
  EXPECT_FALSE(request->release_response_received);
  EXPECT_TRUE(request->release_future.valid());
  EXPECT_FALSE(send("start"));
  EXPECT_FALSE(send("pick"));
  process_release(delayed_release_header);
  for (int i = 0; i < 500 && !request->release_response_received; ++i) pump();
  ASSERT_TRUE(request->release_response_received);
  EXPECT_EQ(releases_processed, 1);
  EXPECT_TRUE(request->release_timed_out);
  EXPECT_EQ(request->release_error, "Pick release unanswered for 5 s");
  EXPECT_TRUE(manager->demo_faulted());
  EXPECT_FALSE(send("start"));
  EXPECT_FALSE(send("pick"));
  EXPECT_EQ(picks, 2);
}

class DemoDeferredResumeTest : public DemoDeferredReleaseTest {
protected:
  void SetUp() override {
    max_rounds = 2;
    DemoDeferredReleaseTest::SetUp();
  }
};

TEST_F(DemoDeferredResumeTest, ResumableCheckpointWaitsForReleaseConfirmation) {
  cells = 2;
  refine->may_finish = [this] {
    return refine->runs > 1 || early_picks >= 1;
  };
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  ASSERT_EQ(result.get().result->error_code, "CELL_ROUND_LIMIT");
  ASSERT_TRUE(result.get().result->can_resume);
  ASSERT_TRUE(delayed_release_header && delayed_release_response);
  const auto request = TaskManagerTestAccess::current(*manager);
  ASSERT_TRUE(request && request->result && request->result->stop_confirmed);
  EXPECT_FALSE(request->release_response_received);
  EXPECT_FALSE(send("resume"));
  EXPECT_FALSE(send("start"));
  EXPECT_FALSE(send("pick"));
  EXPECT_EQ(picks, 2);
  release_service->send_response(*delayed_release_header, *delayed_release_response);
  for (int i = 0; i < 500 && !request->release_response_received; ++i) pump();
  ASSERT_TRUE(request->release_response_received);
  EXPECT_FALSE(manager->demo_faulted());
  auto resumed = send("resume"); ASSERT_TRUE(resumed);
  auto finished = client->async_get_result(resumed); wait(finished);
  EXPECT_TRUE(finished.get().result->success);
  EXPECT_EQ(picks, 3);
}


class B2PlaceTest : public DemoTest {
protected:
  using CupAction = action::ApproachCup;
  rclcpp_action::Client<CupAction>::SharedPtr cup_client;
  void SetUp() override {
    DemoTest::SetUp();
    cup_client = rclcpp_action::create_client<CupAction>(node, "/place_cup");
    ASSERT_TRUE(cup_client->wait_for_action_server(2s));
  }
  rclcpp_action::ClientGoalHandle<CupAction>::SharedPtr send_place(
      bool execute = true, const std::string & arm = "left") {
    pump();
    CupAction::Goal goal;
    goal.arm = arm;
    goal.cup_id = "cup";
    goal.execute = execute;
    auto accepted = cup_client->async_send_goal(goal);
    wait(accepted);
    return accepted.get();
  }
  void hold_return_at_place() {
    handover_back->may_finish = [this] { side.stall = true; return true; };
  }
};

class CupBackTaskTest : public B2PlaceTest {
protected:
  void SetUp() override {
    place_sequence = "cup_right_return";
    B2PlaceTest::SetUp();
    side.stall_cup_back = true;
    back_client = rclcpp_action::create_client<CupAction>(node, "/handover_cup_back");
    ASSERT_TRUE(back_client->wait_for_action_server(2s));
  }

  CupMotion & handover_back_module() override {
    config.smooth_motion = true;
    config.cup_back_return_sequence = "cup_back_right_return";
    cup_config.other_arm_return_sequence = "right_return";
    cup_config.place_return_sequence = place_sequence;
    Step open{"receiver_open", "gripper", "left", {0.0}};
    Step insert{"cup_insert", "linear", "left", {.38, -.05, .95, 0, 0, 0, 1}, "base_link"};
    Step close{"receiver_close", "gripper", "left", {.8}};
    Step release{"giver_release", "gripper", "right", {0.0}};
    Step retreat{"cup_retreat", "linear", "right", {.38, -.16, 1., 0, 0, 0, 1}, "base_link"};
    Step exit{"cup_exit", "joint", "right", {.1}};
    exit.exit_along_line = exit.endpoints_only = true;
    Step home{"giver_home", "joint", "right", {.2}};
    config.motion_sequences["cup_right_to_left"].steps = {open};
    config.motion_sequences["cup_right_to_left_grasp"].steps = {insert, close};
    config.motion_sequences["cup_right_to_left_release"].steps = {release, retreat};
    config.motion_sequences["right_return"].steps = {home};
    config.motion_sequences["cup_right_return"].steps = {home};
    home.strict_objects = {"demo_place_cup"};
    config.motion_sequences[config.cup_back_return_sequence].steps = {exit, home};
    back = std::make_unique<CupHandoverMotion>(config, cup_config, *context, executor, scene, "right");
    return *back;
  }

  bool until(const std::function<bool()> & condition) {
    const auto started = Clock::now();
    while (!condition() && elapsed(started) < 4.) pump();
    return condition();
  }

  bool back_started() {
    return until([&] { return !side.order.empty() && side.order.back() == "cup_back_right_return"; });
  }

  auto send_back() {
    CupAction::Goal request;
    request.arm = "right";
    request.cup_id = "cup";
    request.execute = true;
    auto accepted = back_client->async_send_goal(request);
    wait(accepted);
    return accepted.get();
  }

  std::unique_ptr<CupHandoverMotion> back;
  rclcpp_action::Client<CupAction>::SharedPtr back_client;
};

TEST_F(CupBackTaskTest, DemoPlaceWaitsForExitAndReusesTheRunningOrArrivedReturn) {
  for (bool arrived : {false, true}) {
    SCOPED_TRACE(arrived);
    side.stall_cup_back = true;
    side.cup_exit_passed = side.home = false;
    const auto placements = place->runs;
    const auto returns = std::count(side.order.begin(), side.order.end(), "cup_back_right_return");
    auto goal = send();
    ASSERT_TRUE(goal);
    ASSERT_TRUE(until([&] {
      return std::count(side.order.begin(), side.order.end(), "cup_back_right_return") > returns;
    }));
    const auto starts = side.starts;
    side.state.motion_sent = true;
    for (int i = 0; i < 40; ++i) pump();
    EXPECT_EQ(place->runs, placements);
    side.cup_exit_passed = true;
    if (arrived) {
      side.state.state = ExecutionState::Succeeded;
      side.home = true;
    }
    ASSERT_TRUE(until([&] { return place->runs > placements; }));
    EXPECT_EQ(side.starts, starts);
    EXPECT_EQ(side.state.state, arrived ? ExecutionState::Succeeded : ExecutionState::Running);
    side.stall_cup_back = false;
    auto result = client->async_get_result(goal);
    wait(result);
    ASSERT_TRUE(result.get().result->success) << result.get().result->message;
    cell_picks = 0;
  }
}

TEST_F(CupBackTaskTest, StandaloneBackWaitsForHomeAndPlaceDoesNotRestartTheReturn) {
  auto goal = send_back();
  ASSERT_TRUE(goal);
  ASSERT_TRUE(back_started());
  auto result = back_client->async_get_result(goal);
  side.state.motion_sent = true;
  side.cup_exit_passed = true;
  ASSERT_TRUE(until([&] { return back->result().sequence_completed; }));
  EXPECT_EQ(result.wait_for(0s), std::future_status::timeout);
  EXPECT_FALSE(send_place());
  side.state.state = ExecutionState::Succeeded;
  side.home = true;
  wait(result);
  EXPECT_TRUE(result.get().result->success);
  auto placement = send_place();
  ASSERT_TRUE(placement);
  auto placed = cup_client->async_get_result(placement);
  wait(placed);
  EXPECT_TRUE(placed.get().result->success);
  EXPECT_EQ(side.order, std::vector<std::string>{"cup_back_right_return"});
}

TEST_F(CupBackTaskTest, BeforeMotionFallbackClearsFailureAndStartsLegacyReturnAtPlace) {
  auto goal = send();
  ASSERT_TRUE(goal);
  ASSERT_TRUE(back_started());
  side.fail(true);
  auto result = client->async_get_result(goal);
  wait(result);
  EXPECT_TRUE(result.get().result->success) << result.get().result->message;
  EXPECT_NE(std::find(executor.executed.begin(), executor.executed.end(), "cup_retreat"),
      executor.executed.end());
  EXPECT_EQ(side.order, (std::vector<std::string>{
      "right_return", "cup_back_right_return", "cup_right_return"}));
  EXPECT_FALSE(TaskManagerTestAccess::side_failed(*manager));
}

TEST_F(CupBackTaskTest, StandaloneCancelAfterExitWaitsForTheRightArmStop) {
  side.cancel_stalls = true;
  auto goal = send_back();
  ASSERT_TRUE(goal);
  ASSERT_TRUE(back_started());
  side.state.motion_sent = true;
  side.cup_exit_passed = true;
  ASSERT_TRUE(until([&] { return back->result().sequence_completed; }));
  auto result = back_client->async_get_result(goal);
  auto cancel = back_client->async_cancel_goal(goal);
  wait(cancel);
  ASSERT_EQ(cancel.get()->goals_canceling.size(), 1u);
  EXPECT_EQ(side.cancels, 1);
  EXPECT_EQ(result.wait_for(0s), std::future_status::timeout);
  side.state.state = ExecutionState::Cancelled;
  wait(result);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_FALSE(result.get().result->success);
}

TEST_F(CupBackTaskTest, SideFailureBeforeExitAbortsBackAndBlocksStandalonePlace) {
  auto goal = send_back();
  ASSERT_TRUE(goal);
  ASSERT_TRUE(back_started());
  side.fail(false);
  side.state.motion_sent = true;
  auto result = back_client->async_get_result(goal);
  wait(result);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(result.get().result->error_code, "SIDE_ARM_FAILED");
  EXPECT_FALSE(send_place());
  EXPECT_EQ(place->runs, 0);
}

TEST_F(B2PlaceTest, DemoStartsPlaceReturnAndWaitsBeforeFinalInitial) {
  hold_return_at_place();
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal);
  for (int i = 0; i < 1500 && place->runs == 0; ++i) pump();
  ASSERT_EQ(place->runs, 1);
  for (int i = 0; i < 50; ++i) pump();
  EXPECT_FALSE(place->running());
  EXPECT_EQ(side.starts, 2); // APPROACH_CUP and PLACE_CUP share the existing port.
  EXPECT_EQ(std::count(executor.executed.begin(), executor.executed.end(), "initial_test"), 1);
  EXPECT_NE(result.wait_for(0s), std::future_status::ready);
  side.stall = false;
  wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(std::count(executor.executed.begin(), executor.executed.end(), "initial_test"), 2);
}

TEST_F(B2PlaceTest, StandalonePlaceSuccessMayPrecedeTheSideCompletion) {
  side.stall = true;
  auto goal = send_place(); ASSERT_TRUE(goal);
  auto result = cup_client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(side.starts, 1);
  EXPECT_EQ(side.state.state, ExecutionState::Running);
  EXPECT_FALSE(send("initial"));
  side.stall = false;
  for (int i = 0; i < 50 && !manager->can_shutdown(); ++i) pump();
  auto initial_goal = send("initial"); ASSERT_TRUE(initial_goal);
  auto finished = client->async_get_result(initial_goal); wait(finished);
  EXPECT_TRUE(finished.get().result->success);
}

TEST_F(B2PlaceTest, PreviewAndOtherArmNeverStartTheSide) {
  auto preview = send_place(false); ASSERT_TRUE(preview);
  auto preview_result = cup_client->async_get_result(preview); wait(preview_result);
  EXPECT_TRUE(preview_result.get().result->success);
  auto other = send_place(true, "right"); ASSERT_TRUE(other);
  auto other_result = cup_client->async_get_result(other); wait(other_result);
  EXPECT_EQ(side.starts, 0);
  EXPECT_FALSE(send_place(true, "invalid"));
}

TEST_F(B2PlaceTest, PreparationAndActualStartRefusalNeverStartTheSide) {
  place->refuse_ready = true;
  EXPECT_FALSE(send_place());
  EXPECT_EQ(side.starts, 0);
  place->refuse_ready = false;
  place->refuse_start = true;
  auto refused = send_place(); ASSERT_TRUE(refused);
  auto result = cup_client->async_get_result(refused); wait(result);
  EXPECT_EQ(result.get().result->error_code, "NOT_READY");
  EXPECT_EQ(side.starts, 0);
}

TEST_F(B2PlaceTest, MissingSidePortRejectsPlaceAndHandoverBackBeforeStarting) {
  TaskManagerTestAccess::remove_side(*manager);
  EXPECT_FALSE(send_place());
  EXPECT_EQ(place->runs, 0);
  auto back = rclcpp_action::create_client<CupAction>(node, "/handover_cup_back");
  ASSERT_TRUE(back->wait_for_action_server(2s));
  CupAction::Goal request;
  request.arm = "right"; request.cup_id = "cup"; request.execute = true;
  auto accepted = back->async_send_goal(request); wait(accepted);
  EXPECT_FALSE(accepted.get());
  EXPECT_EQ(handover_back->runs, 0);
}

TEST_F(B2PlaceTest, SideStartFailureAbortsBeforeTheFirstPlaceTick) {
  side.refuse = true;
  auto goal = send_place(); ASSERT_TRUE(goal);
  auto result = cup_client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  EXPECT_EQ(result.get().result->error_code, "SIDE_BEFORE_MOTION");
  EXPECT_FALSE(place->running());
  EXPECT_TRUE(executor.executed.empty());
}

TEST_F(B2PlaceTest, SideFailureAfterMotionStopsStandalonePlaceAndReportsIt) {
  side.stall = place->stall = true;
  auto goal = send_place(); ASSERT_TRUE(goal);
  side.fail(false);
  auto result = cup_client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  EXPECT_EQ(result.get().result->error_code, "SIDE_ARM_FAILED");
  EXPECT_FALSE(place->running());
}

TEST_F(B2PlaceTest, OperatorCancelStopsTheStandaloneSideAndWaitsForItsStop) {
  side.stall = place->stall = true;
  side.cancel_stalls = true;
  auto goal = send_place(); ASSERT_TRUE(goal);
  auto cancel = cup_client->async_cancel_goal(goal); wait(cancel);
  auto result = cup_client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_GE(side.cancels, 1);
  EXPECT_FALSE(manager->can_shutdown());
  side.state = {ExecutionState::Cancelled, "CANCELLED", "stopped"};
  pump();
  EXPECT_TRUE(manager->can_shutdown());
}

TEST_F(B2PlaceTest, PlaceRetryKeepsAnAlreadyRunningSide) {
  side.stall = true;
  place->failures = 1;
  auto first = send_place(); ASSERT_TRUE(first);
  auto failed = cup_client->async_get_result(first); wait(failed);
  EXPECT_FALSE(failed.get().result->success);
  EXPECT_EQ(side.cancels, 0);
  auto retry = send_place(); ASSERT_TRUE(retry);
  auto result = cup_client->async_get_result(retry); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(side.starts, 1);
  side.stall = false;
}

TEST_F(B2PlaceTest, UnconfirmedSideStopLatchesTheManagerAgainstFurtherGoals) {
  side.stall = place->stall = true;
  auto goal = send_place(); ASSERT_TRUE(goal);
  side.state = {ExecutionState::StopUnconfirmed, "STOP_UNCONFIRMED", "unknown stop"};
  auto result = cup_client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().result->error_code, "STOP_UNCONFIRMED");
  EXPECT_TRUE(manager->demo_faulted());
  EXPECT_FALSE(send_place());
  EXPECT_FALSE(send("initial"));
}

TEST_F(B2PlaceTest, DemoPlaceFailureLeavesTheSideRunningAndLateSideFailureInvalidatesResume) {
  hold_return_at_place();
  place->failures = 1;
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  EXPECT_EQ(side.cancels, 0);
  EXPECT_EQ(side.state.state, ExecutionState::Running);
  side.fail(false);
  pump();
  EXPECT_FALSE(send("resume"));
}


TEST_F(B2PlaceTest, DemoPlaceSideStartFailureNeverTicksPlaceOrStartsFinalInitial) {
  handover_back->may_finish = [this] { side.refuse = true; return true; };
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  EXPECT_EQ(result.get().result->error_code, "SIDE_BEFORE_MOTION");
  EXPECT_EQ(result.get().result->last_completed_stage, "HANDOVER_CUP_BACK");
  EXPECT_EQ(side.starts, 2);
  EXPECT_FALSE(place->running());
  EXPECT_EQ(std::count(executor.executed.begin(), executor.executed.end(), "initial_test"), 1);
}

TEST_F(B2PlaceTest, DemoPlaceSideFailureStopsTheStageAndPreventsFinalInitial) {
  hold_return_at_place();
  place->stall = true;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 1500 && place->runs == 0; ++i) pump();
  ASSERT_EQ(place->runs, 1);
  side.fail(false);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().result->error_code, "SIDE_ARM_FAILED");
  EXPECT_FALSE(result.get().result->can_resume);
  EXPECT_FALSE(place->running());
  EXPECT_EQ(std::count(executor.executed.begin(), executor.executed.end(), "initial_test"), 1);
}

TEST_F(B2PlaceTest, DemoOperatorCancelAtPlaceStopsBothBranches) {
  hold_return_at_place();
  place->stall = true;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 1500 && place->runs == 0; ++i) pump();
  ASSERT_EQ(place->runs, 1);
  auto cancel = client->async_cancel_goal(goal); wait(cancel);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_GE(side.cancels, 1);
  EXPECT_FALSE(place->running());
  EXPECT_FALSE(result.get().result->can_resume);
}

TEST_F(B2PlaceTest, PlaceReadinessRefusalInTheDemoDoesNotStartAnotherSide) {
  place->refuse_ready = true;
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().result->error_code, "NOT_READY");
  EXPECT_EQ(place->runs, 0);
  EXPECT_EQ(side.starts, 1); // Only the unchanged menu 4 return started.
}

class B2PairedPlaceTest : public B2PlaceTest {
protected:
  void SetUp() override {
    independent = false;
    B2PlaceTest::SetUp();
  }
};

TEST_F(B2PairedPlaceTest, DisabledIndependentReturnNeedsNoPortForStandalonePlace) {
  TaskManagerTestAccess::remove_side(*manager);
  auto goal = send_place(); ASSERT_TRUE(goal);
  auto result = cup_client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(side.starts, 0);
}

// Empty approach.place_return_sequence (the demo order is pinned in RefineSuccessStartsTheLeftReturnAfterTheRound).
TEST_F(B2PlaceTest, EmptyPlaceSequenceKeepsRightReturnForStandalonePlace) {
  auto goal = send_place(); ASSERT_TRUE(goal);
  auto result = cup_client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(side.order, (std::vector<std::string>{"right_return"}));
}

// approach.place_return_sequence set: menu 0 runs its own right sequence, menu 4 keeps right_return.
class B2NamedPlaceTest : public B2PlaceTest {
protected:
  void SetUp() override {
    place_sequence = "cup_right_return";
    B2PlaceTest::SetUp();
  }
};

TEST_F(B2NamedPlaceTest, DemoRunsTheNamedSequenceAtPlaceAndRightReturnAtApproach) {
  side.left_supported = true;
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(side.order,
      (std::vector<std::string>{"right_return", "left_return", "cup_right_return"}));
}

TEST_F(B2NamedPlaceTest, StandaloneApproachKeepsRightReturnAndPlaceRunsTheNamedSequence) {
  auto approach_client = rclcpp_action::create_client<CupAction>(node, "/approach_cup");
  ASSERT_TRUE(approach_client->wait_for_action_server(2s));
  CupAction::Goal request;
  request.arm = "left"; request.cup_id = "cup"; request.execute = true;
  auto accepted = approach_client->async_send_goal(request); wait(accepted);
  ASSERT_TRUE(accepted.get());
  auto approached = approach_client->async_get_result(accepted.get()); wait(approached);
  EXPECT_TRUE(approached.get().result->success);
  for (int i = 0; i < 50 && !manager->can_shutdown(); ++i) pump();
  auto goal = send_place(); ASSERT_TRUE(goal);
  auto result = cup_client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(side.order, (std::vector<std::string>{"right_return", "cup_right_return"}));
}

TEST_F(B2NamedPlaceTest, NamedRightReturnSuccessCountsAsTheRightReturnTime) {
  auto goal = send_place(); ASSERT_TRUE(goal);
  auto result = cup_client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  for (int i = 0; i < 50 && !manager->can_shutdown(); ++i) pump();
  EXPECT_EQ(side.left_starts, 0);
  EXPECT_GE(TaskManagerTestAccess::side_seconds(*manager), 0);
  EXPECT_LT(TaskManagerTestAccess::left_seconds(*manager), 0);
}

TEST_F(B2NamedPlaceTest, NamedRightFailureBeforeMotionStopsPlaceUnlikeTheLeftRule) {
  side.stall = place->stall = true;
  auto goal = send_place(); ASSERT_TRUE(goal);
  side.fail(true);
  auto result = cup_client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  EXPECT_EQ(result.get().result->error_code, "SIDE_BEFORE_MOTION");
  EXPECT_FALSE(place->running());
}

TEST_F(B2NamedPlaceTest, DemoNamedRightFailureBeforeMotionStopsThePlaceStage) {
  hold_return_at_place();
  place->stall = true;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 1500 && place->runs == 0; ++i) pump();
  ASSERT_EQ(place->runs, 1);
  side.fail(true);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().result->error_code, "SIDE_BEFORE_MOTION");
  EXPECT_FALSE(place->running());
  EXPECT_EQ(std::count(executor.executed.begin(), executor.executed.end(), "initial_test"), 1);
}

TEST_F(B2NamedPlaceTest, PlaceRetryKeepsTheRunningNamedReturn) {
  side.stall = true;
  place->failures = 1;
  auto first = send_place(); ASSERT_TRUE(first);
  auto failed = cup_client->async_get_result(first); wait(failed);
  EXPECT_FALSE(failed.get().result->success);
  auto retry = send_place(); ASSERT_TRUE(retry);
  auto result = cup_client->async_get_result(retry); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(side.order, (std::vector<std::string>{"cup_right_return"}));
  EXPECT_EQ(side.cancels, 0);
  side.stall = false;
}

class B2UnknownPlaceTest : public B2PlaceTest {
protected:
  void SetUp() override {
    place_sequence = "missing_return";
    B2PlaceTest::SetUp();
  }
};

TEST_F(B2UnknownPlaceTest, PlaceSequenceWithoutARightArmRejectsPlaceAndHandoverBack) {
  EXPECT_FALSE(send_place());
  auto back = rclcpp_action::create_client<CupAction>(node, "/handover_cup_back");
  ASSERT_TRUE(back->wait_for_action_server(2s));
  CupAction::Goal request;
  request.arm = "right"; request.cup_id = "cup"; request.execute = true;
  auto accepted = back->async_send_goal(request); wait(accepted);
  EXPECT_FALSE(accepted.get());
  EXPECT_EQ(side.starts, 0);
  EXPECT_EQ(place->runs, 0);
}

class B2LeftPlaceTest : public B2PlaceTest {
protected:
  void SetUp() override {
    place_sequence = "left_return";
    B2PlaceTest::SetUp();
  }
};

TEST_F(B2LeftPlaceTest, LeftArmPlaceSequenceIsRejected) {
  side.left_supported = true;
  EXPECT_FALSE(send_place());
  EXPECT_EQ(side.left_starts, 0);
  EXPECT_EQ(place->runs, 0);
}

TEST_F(DemoTest, ApproachStartsTheSideReturnAndRefineDoesNotWaitForIt) {
  side.stall = true;
  refine->stall = true;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 1000 && refine->runs == 0; ++i) pump();
  ASSERT_EQ(refine->runs, 1);
  EXPECT_EQ(side.starts, 1);
  EXPECT_EQ(approach->runs, 1);
  EXPECT_EQ(side.state.state, ExecutionState::Running); // Not finished, yet REFINE_CUP runs.
  side.stall = false;
  refine->stall = false;
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
}

class ContinuousHandoverTest : public DemoTest {
protected:
  void SetUp() override {
    DemoTest::SetUp();
    config.smooth_motion = true;
    config.handover_return_sequence = "handover_right_return";
    auto & handover = config.motion_sequences.at("right_to_left");
    Step face{"face_each_other", "dual_joint"};
    face.left_target = {.1};
    face.right_target = {-.1};
    Step release{"giver_release", "gripper", "right", {0.0}};
    Step fallback = face;
    fallback.name = "retreat_together";
    fallback.left_target = {.2};
    fallback.right_target = {-.2};
    handover.steps = {face, release, fallback};
    auto reverse = handover;
    reverse.direction = "left_to_right";
    reverse.steps[1].arm = "left";
    config.motion_sequences.emplace(reverse.direction, reverse);
    Step right{"right_retreat", "joint", "right", fallback.right_target};
    right.endpoints_only = right.exit_along_line = true;
    Step home{"giver_home", "joint", "right", {0.0}};
    config.motion_sequences.emplace(config.handover_return_sequence,
        MotionSequence{config.handover_return_sequence, "right", "left", {right, home}});
    Step left{"left_retreat", "joint", "left", fallback.left_target};
    config.motion_sequences.emplace("handover_left_retreat",
        MotionSequence{"handover_left_retreat", "right", "left", {left}});
    manual = rclcpp_action::create_client<action::Handover>(node, "/handover");
    ASSERT_TRUE(manual->wait_for_action_server(2s));
    side.stall = true;
  }

  bool until(const std::function<bool()> & condition) {
    const auto started = Clock::now();
    while (!condition() && elapsed(started) < 3.) pump();
    return condition();
  }

  bool ran(const std::string & name) const {
    return std::find(executor.executed.begin(), executor.executed.end(), name) != executor.executed.end();
  }

  bool left_finished() {
    return until([&] { return handover->result().sequence_completed; });
  }

  auto send_handover(const std::string & direction = "right_to_left") {
    action::Handover::Goal goal;
    goal.direction = direction;
    auto accepted = manual->async_send_goal(goal);
    wait(accepted);
    return accepted.get();
  }

  rclcpp_action::Client<action::Handover>::SharedPtr manual;
};

TEST_F(ContinuousHandoverTest, WaitsForRightGoalBeforeLeftAndBothArmsBeforeStandaloneSuccess) {
  auto goal = send_handover();
  ASSERT_TRUE(goal);
  auto result = manual->async_get_result(goal);
  ASSERT_TRUE(until([&] { return side.starts == 1; }));
  ASSERT_EQ(side.releases.size(), 1u);
  EXPECT_EQ(side.releases.front().target, std::vector<double>{0.0});
  EXPECT_EQ(handover->result().last_completed_step, "giver_release");
  for (int i = 0; i < 20; ++i) pump();
  EXPECT_FALSE(ran("left_retreat"));
  EXPECT_FALSE(ran("retreat_together"));
  side.state.motion_sent = side.state.goal_response_pending = true;
  for (int i = 0; i < 20; ++i) pump();
  EXPECT_FALSE(ran("left_retreat"));
  side.state.goal_response_pending = false;
  ASSERT_TRUE(left_finished());
  EXPECT_TRUE(ran("left_retreat"));
  EXPECT_EQ(result.wait_for(0s), std::future_status::timeout);
  side.state.state = ExecutionState::Succeeded;
  wait(result);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_TRUE(result.get().result->sequence_completed);
  EXPECT_EQ(side.starts, 1);
}

TEST_F(ContinuousHandoverTest, ApproachDoesNotRestartTheRunningOrCompletedReturn) {
  for (bool arrived : {false, true}) {
    SCOPED_TRACE(arrived);
    const int starts = side.starts;
    side.stall = true;
    refine->stall = true;
    const auto approaches = approach->runs;
    auto goal = send();
    ASSERT_TRUE(goal);
    ASSERT_TRUE(until([&] { return side.starts > starts; }));
    side.state.motion_sent = true;
    if (arrived) side.state.state = ExecutionState::Succeeded;
    ASSERT_TRUE(until([&] { return approach->runs > approaches; }));
    EXPECT_EQ(side.starts, starts + 1);
    EXPECT_EQ(side.state.state, arrived ? ExecutionState::Succeeded : ExecutionState::Running);
    EXPECT_EQ(side.order.back(), "handover_right_return");
    side.stall = refine->stall = false;
    auto result = client->async_get_result(goal);
    wait(result);
    ASSERT_TRUE(result.get().result->success);
    cell_picks = 0;
  }
}

TEST_F(ContinuousHandoverTest, FallbackConsumesABeforeMotionFailureDuringTheMainTick) {
  bool failed_once = false;
  executor.on_tick = [&] {
    if (!failed_once && side.starts == 1) {
      failed_once = true;
      side.fail(true);
      side.stall = false;
    }
  };
  auto goal = send();
  ASSERT_TRUE(goal);
  ASSERT_TRUE(until([&] { return approach->runs == 1; }));
  EXPECT_TRUE(ran("retreat_together"));
  EXPECT_FALSE(ran("left_retreat"));
  EXPECT_EQ(side.order, (std::vector<std::string>{"handover_right_return", "right_return"}));
  EXPECT_FALSE(TaskManagerTestAccess::side_failed(*manager));
  auto result = client->async_get_result(goal);
  wait(result);
  EXPECT_TRUE(result.get().result->success) << result.get().result->message;
}

TEST_F(ContinuousHandoverTest, RejectedRightGoalFallsBackBeforeEitherRetreatStarts) {
  auto goal = send_handover();
  ASSERT_TRUE(goal);
  ASSERT_TRUE(until([&] { return side.starts == 1; }));
  side.state.motion_sent = side.state.goal_response_pending = true;
  pump();
  side.fail(true);
  side.state.motion_sent = true;
  auto result = manual->async_get_result(goal);
  ASSERT_TRUE(until([&] { return side.starts == 2; }));
  EXPECT_EQ(side.order.back(), "right_return");
  EXPECT_EQ(result.wait_for(0s), std::future_status::timeout);
  side.state.state = ExecutionState::Succeeded;
  wait(result);
  EXPECT_TRUE(result.get().result->sequence_completed);
  EXPECT_TRUE(ran("retreat_together"));
  EXPECT_FALSE(ran("left_retreat"));
  EXPECT_FALSE(TaskManagerTestAccess::side_failed(*manager));
}

TEST_F(ContinuousHandoverTest, LeftRetreatFailureLeavesTheRightReturnRunning) {
  executor.rejected_step = "left_retreat";
  auto goal = send_handover();
  ASSERT_TRUE(goal);
  ASSERT_TRUE(until([&] { return side.starts == 1; }));
  side.state.motion_sent = true;
  auto result = manual->async_get_result(goal);
  wait(result);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(result.get().result->error_code, "EXECUTION_FAILED");
  EXPECT_EQ(side.state.state, ExecutionState::Running);
  EXPECT_EQ(side.cancels, 0);
}

TEST_F(ContinuousHandoverTest, RightFailureAfterSendingAbortsStandaloneHandover) {
  auto goal = send_handover();
  ASSERT_TRUE(goal);
  ASSERT_TRUE(until([&] { return side.starts == 1; }));
  side.state.motion_sent = true;
  ASSERT_TRUE(left_finished());
  side.fail(false);
  auto result = manual->async_get_result(goal);
  wait(result);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(result.get().result->error_code, "SIDE_ARM_FAILED");
  EXPECT_FALSE(result.get().result->sequence_completed);
  EXPECT_FALSE(ran("retreat_together"));
}

TEST_F(ContinuousHandoverTest, StandaloneCancelAfterLeftRetreatWaitsForTheRightStop) {
  side.cancel_stalls = true;
  auto goal = send_handover();
  ASSERT_TRUE(goal);
  ASSERT_TRUE(until([&] { return side.starts == 1; }));
  side.state.motion_sent = true;
  ASSERT_TRUE(left_finished());
  auto result = manual->async_get_result(goal);
  auto cancel = manual->async_cancel_goal(goal);
  wait(cancel);
  ASSERT_EQ(cancel.get()->goals_canceling.size(), 1u);
  EXPECT_EQ(side.cancels, 1);
  EXPECT_EQ(result.wait_for(0s), std::future_status::timeout);
  side.state.state = ExecutionState::Cancelled;
  wait(result);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_FALSE(result.get().result->sequence_completed);
}

TEST_F(ContinuousHandoverTest, CancelDuringReleaseDiscardsPreparationWithoutStartingEitherRetreat) {
  auto goal = send_handover();
  ASSERT_TRUE(goal);
  ASSERT_TRUE(until([&] { return !side.releases.empty(); }));
  executor.stall = true;
  auto cancel = manual->async_cancel_goal(goal);
  wait(cancel);
  auto result = manual->async_get_result(goal);
  wait(result);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(side.discards, 1);
  EXPECT_EQ(side.starts, 0);
  EXPECT_FALSE(ran("retreat_together"));
  EXPECT_FALSE(ran("left_retreat"));
}

TEST_F(ContinuousHandoverTest, TimesOutBeforeDispatchAndFallsBack) {
  config.planning_time = .04;
  auto goal = send_handover();
  ASSERT_TRUE(goal);
  auto result = manual->async_get_result(goal);
  ASSERT_TRUE(until([&] { return side.starts == 2; }));
  side.state.state = ExecutionState::Succeeded;
  wait(result);
  EXPECT_TRUE(result.get().result->sequence_completed);
  EXPECT_EQ(side.cancels, 1);
  EXPECT_TRUE(ran("retreat_together"));
  EXPECT_FALSE(ran("left_retreat"));
}

TEST_F(ContinuousHandoverTest, TimesOutOnAnUnansweredGoalAndStopsWithoutFallback) {
  config.planning_time = .08;
  auto goal = send_handover();
  ASSERT_TRUE(goal);
  ASSERT_TRUE(until([&] { return side.starts == 1; }));
  side.state.motion_sent = side.state.goal_response_pending = true;
  auto result = manual->async_get_result(goal);
  wait(result);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(result.get().result->error_code, "SIDE_ARM_FAILED");
  EXPECT_EQ(side.cancels, 1);
  EXPECT_FALSE(ran("retreat_together"));
  EXPECT_FALSE(ran("left_retreat"));
}

TEST_F(ContinuousHandoverTest, ReverseAndDisabledHandoverKeepTheCoordinatedRetreat) {
  auto reverse = send_handover("left_to_right");
  ASSERT_TRUE(reverse);
  auto reversed = manual->async_get_result(reverse);
  wait(reversed);
  EXPECT_TRUE(reversed.get().result->sequence_completed);
  EXPECT_TRUE(ran("retreat_together"));
  executor.executed.clear();
  config.handover_return_sequence.clear();
  auto goal = send_handover();
  ASSERT_TRUE(goal);
  auto result = manual->async_get_result(goal);
  wait(result);
  EXPECT_TRUE(result.get().result->sequence_completed);
  EXPECT_TRUE(ran("retreat_together"));
  EXPECT_EQ(side.starts, 0);
  EXPECT_TRUE(side.releases.empty());
}

TEST_F(ContinuousHandoverTest, PrepareHandoverOnlyMovesToTheFacePose) {
  manual = rclcpp_action::create_client<action::Handover>(node, "/prepare_handover");
  ASSERT_TRUE(manual->wait_for_action_server(2s));
  auto goal = send_handover();
  ASSERT_TRUE(goal);
  auto result = manual->async_get_result(goal);
  wait(result);
  EXPECT_TRUE(result.get().result->sequence_completed);
  EXPECT_EQ(executor.executed, std::vector<std::string>{"face_each_other"});
  EXPECT_TRUE(side.releases.empty());
  EXPECT_EQ(side.starts, 0);
}

TEST_F(DemoTest, PickWaitsForTheSideReturnAndStartsWhenItArrives) {
  cells = 2;
  side.stall = true;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 1000 && refine->runs == 0; ++i) pump();
  ASSERT_EQ(refine->runs, 1);
  for (int i = 0; i < 200; ++i) pump(); // REFINE_CUP done; the next PICK_DYNAMIXEL must wait.
  EXPECT_EQ(picks, 1);
  EXPECT_EQ(handovers(executor), 1);
  side.stall = false;
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(picks, 3);
  EXPECT_EQ(handovers(executor), 2);
}

TEST_F(DemoTest, SideFailureBeforeMotionFailsApproachWithoutStartingIt) {
  side.refuse = true;
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  EXPECT_EQ(result.get().result->error_code, "SIDE_BEFORE_MOTION");
  EXPECT_TRUE(result.get().result->can_resume); // Before motion: retried, then resumable.
  EXPECT_EQ(side.starts, 3);                     // demo.max_retries = 2.
  EXPECT_EQ(approach->runs, 0);
  EXPECT_EQ(result.get().result->last_completed_stage, "HANDOVER");
}

TEST_F(DemoTest, SideFailureAfterMotionEndsTheDemoWithoutResume) {
  side.stall = true;
  refine->stall = true;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 1000 && refine->runs == 0; ++i) pump();
  ASSERT_EQ(refine->runs, 1);
  side.fail(false);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  EXPECT_EQ(result.get().result->error_code, "SIDE_ARM_FAILED");
  EXPECT_FALSE(result.get().result->can_resume);
  EXPECT_EQ(picks, 1);
  EXPECT_FALSE(send("resume"));
}

TEST_F(DemoTest, CancelStopsTheSideAndShutdownWaitsForItsStop) {
  side.stall = true;
  side.cancel_stalls = true;
  refine->stall = true;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 1000 && refine->runs == 0; ++i) pump();
  ASSERT_EQ(refine->runs, 1);
  auto cancel = client->async_cancel_goal(goal); wait(cancel);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_GE(side.cancels, 1);
  EXPECT_FALSE(manager->can_shutdown()); // The side stop is not confirmed yet.
  EXPECT_FALSE(send());
  side.state = {ExecutionState::Cancelled, "CANCELLED", "stopped"};
  pump();
  EXPECT_TRUE(manager->can_shutdown());
}

TEST_F(DemoTest, RetryableRefineFailureKeepsTheSideReturnAndContinues) {
  side.stall = true;
  refine->failures = 1;
  refine->failure = "RIM_NOT_CONFIRMED"; // Retryable before motion.
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 1000 && refine->runs < 2; ++i) pump();
  ASSERT_EQ(refine->runs, 2);
  EXPECT_EQ(side.cancels, 0);
  EXPECT_EQ(side.starts, 1);
  EXPECT_EQ(side.state.state, ExecutionState::Running);
  side.stall = false;
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
}

TEST_F(DemoTest, StageFailureEndsDemoWhileTheSideFinishesThenResumeWorks) {
  side.stall = true;
  refine->failures = 3; // Retries used up: resumable as before.
  refine->failure = "RIM_NOT_CONFIRMED";
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().result->error_code, "RIM_NOT_CONFIRMED");
  EXPECT_TRUE(result.get().result->can_resume);
  EXPECT_EQ(side.cancels, 0);
  EXPECT_EQ(side.state.state, ExecutionState::Running);
  EXPECT_FALSE(manager->can_shutdown());
  EXPECT_FALSE(send("resume")); // Rejected until the side return ends.
  EXPECT_FALSE(send());
  side.stall = false;
  for (int i = 0; i < 50 && !manager->can_shutdown(); ++i) pump();
  EXPECT_TRUE(manager->can_shutdown());
  auto resumed = send("resume"); ASSERT_TRUE(resumed);
  auto finished = client->async_get_result(resumed); wait(finished);
  EXPECT_TRUE(finished.get().result->success);
  EXPECT_EQ(refine->runs, 4);
}

TEST_F(DemoTest, SideFailureAfterTheDemoEndedBlocksResume) {
  side.stall = true;
  refine->failures = 3;
  refine->failure = "RIM_NOT_CONFIRMED";
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  ASSERT_TRUE(result.get().result->can_resume);
  side.fail(false);
  for (int i = 0; i < 10; ++i) pump();
  EXPECT_FALSE(send("resume"));
}

// demo.independent_return = false: the approach pairs the return itself as before.
class DemoPairedReturnTest : public DemoTest {
protected:
  void SetUp() override {
    independent = false;
    DemoTest::SetUp();
  }
};

TEST_F(DemoPairedReturnTest, NoSideReturnIsStarted) {
  pick_failures = 1;
  approach->failures = 1;
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(side.starts, 0);
  EXPECT_EQ(picks, 3);
  EXPECT_EQ(executor.executed,
      (std::vector<std::string>{"initial_test", "handover_test", "initial_test"}));
  EXPECT_EQ(approach->runs, 2);
}

TEST_F(DemoPrepareTest, EarlyPickWaitsForTheSideReturnDuringRefine) {
  cells = 2;
  side.stall = true;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 1000 && refine->runs == 0; ++i) pump();
  ASSERT_EQ(refine->runs, 1);
  for (int i = 0; i < 100; ++i) pump();
  EXPECT_EQ(early_picks, 0); // Deferred while the side arm returns.
  side.stall = false;
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(events, (std::vector<std::string>{
      "pick", "held_pick_during_refine", "release", "early_result_during_refine"}));
}

TEST_F(DemoPrepareTest, RefineEndingBeforeTheSideReturnSkipsTheEarlyPick) {
  cells = 2;
  side.stall = true;
  refine->may_finish = nullptr; // REFINE_CUP ends before the side arrives.
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 1000 && refine->runs == 0; ++i) pump();
  for (int i = 0; i < 200; ++i) pump();
  EXPECT_EQ(early_picks, 0);
  EXPECT_EQ(picks, 1);
  side.stall = false;
  for (int i = 0; i < 1000 && picks < 2; ++i) pump();
  ASSERT_EQ(picks, 2);
  ASSERT_GE(events.size(), 2u);
  EXPECT_EQ(events[1], "pick"); // An ordinary PICK_DYNAMIXEL request, not a held one.
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
}

TEST_F(DemoTest, RefineSuccessStartsTheLeftReturnAfterTheRound) {
  side.left_supported = true;
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(side.left_starts, 1); // One cell round, one REFINE_CUP.
  EXPECT_EQ(side.order,
      (std::vector<std::string>{"right_return", "left_return", "right_return"}));
}

TEST_F(DemoTest, LeftReturnFollowsTheRunningRightReturn) {
  side.left_supported = true;
  side.stall = true;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 1000 && refine->runs == 0; ++i) pump();
  ASSERT_EQ(refine->runs, 1);
  for (int i = 0; i < 200; ++i) pump(); // REFINE_CUP done while the right return runs.
  EXPECT_EQ(side.left_starts, 0);
  EXPECT_EQ(picks, 1);
  side.stall = false;
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  ASSERT_GE(side.order.size(), 2u);
  EXPECT_EQ(side.order[0], "right_return");
  EXPECT_EQ(side.order[1], "left_return");
}

// demo.cells_per_basket = 1: PICK_CUP, a stage waiting for any side return, follows REFINE_CUP.
class DemoOneCellTest : public DemoTest {
protected:
  void SetUp() override {
    cells_per_basket = 1;
    DemoTest::SetUp();
  }
};

// The deferred left return starts in the tick the right one ends, before tick_demo():
// a stage waiting for the side never sees the slot free between the two returns.
TEST_F(DemoOneCellTest, TheWaitingStageNeverRunsBetweenTheRightAndTheDeferredLeftReturn) {
  side.left_supported = side.stall = side.stall_left = true;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 1000 && refine->runs == 0; ++i) pump();
  ASSERT_EQ(refine->runs, 1);
  for (int i = 0; i < 200; ++i) pump();
  ASSERT_EQ(side.left_starts, 0);
  side.stall = false;
  for (int i = 0; i < 200 && side.left_starts == 0; ++i) pump();
  ASSERT_EQ(side.left_starts, 1);
  for (int i = 0; i < 100; ++i) pump();
  EXPECT_TRUE(pick_cup->requested_arm.empty()); // PICK_CUP waits for the left return.
  side.stall_left = false;
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_FALSE(pick_cup->requested_arm.empty());
}

TEST_F(DemoTest, LeftReturnRefusedBeforeMotionKeepsTheDemoGoing) {
  side.left_supported = side.refuse_left = true;
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(side.left_starts, 1);
  EXPECT_EQ(pick_cup->runs, 1);
}

TEST_F(DemoTest, LeftReturnFailingBeforeMotionKeepsTheDemoGoing) {
  side.left_supported = side.stall_left = true;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 1500 && side.left_starts == 0; ++i) pump();
  ASSERT_EQ(side.left_starts, 1);
  side.fail(true); // e.g. the pair or scene check refused the path: nothing moved.
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(pick_cup->runs, 1);
}

TEST_F(DemoTest, LeftReturnFailingAfterMotionStopsTheDemo) {
  side.left_supported = side.stall_left = true;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 1500 && side.left_starts == 0; ++i) pump();
  ASSERT_EQ(side.left_starts, 1);
  side.fail(false);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  EXPECT_EQ(result.get().result->error_code, "SIDE_ARM_FAILED");
  EXPECT_FALSE(result.get().result->can_resume);
  EXPECT_EQ(pick_cup->runs, 0);
  EXPECT_LE(picks, 2); // The next pick may have started beside the return; no handover follows.
  EXPECT_EQ(handovers(executor), 1);
}

TEST_F(DemoTest, StagesUsingTheLeftArmWaitForTheLeftReturn) {
  EXPECT_TRUE(TaskManagerTestAccess::waits_for_side("PICK_CUP"));
  EXPECT_TRUE(TaskManagerTestAccess::waits_for_side("HANDOVER"));
  EXPECT_FALSE(TaskManagerTestAccess::waits_for_side("PICK_DYNAMIXEL")); // Right arm only.
  cells = 2;
  side.left_supported = side.stall_left = true;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 1500 && side.left_starts == 0; ++i) pump();
  ASSERT_EQ(side.left_starts, 1);
  for (int i = 0; i < 200; ++i) pump();
  EXPECT_EQ(picks, 2); // The next cell pick runs beside the left return ...
  EXPECT_EQ(handovers(executor), 1); // ... and its handover waits for the left arm.
  EXPECT_EQ(pick_cup->runs, 0);
  side.stall_left = false;
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(side.left_starts, 2);
  EXPECT_EQ(handovers(executor), 2);
  EXPECT_EQ(pick_cup->runs, 1);
}

TEST_F(DemoTest, OperatorCancelStopsTheLeftReturn) {
  side.left_supported = side.stall_left = true;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 1500 && side.left_starts == 0; ++i) pump();
  ASSERT_EQ(side.left_starts, 1);
  auto cancel = client->async_cancel_goal(goal); wait(cancel);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_GE(side.cancels, 1);
  EXPECT_EQ(pick_cup->runs, 0);
}

class DemoNoLeftReturnTest : public DemoTest {
protected:
  void SetUp() override {
    left_return = false;
    DemoTest::SetUp();
  }
};

TEST_F(DemoNoLeftReturnTest, DisabledFlagNeverStartsTheLeftReturn) {
  EXPECT_TRUE(node->describe_parameter("demo.left_return_after_refine").read_only);
  EXPECT_FALSE(node->get_parameter("demo.left_return_after_refine").as_bool());
  side.left_supported = true;
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(side.left_starts, 0);
  EXPECT_EQ(side.order, (std::vector<std::string>{"right_return", "right_return"}));
}

TEST_F(DemoTest, StandaloneRefineStartsTheLeftReturnWithoutWaitingAndBlocksLeftCupActions) {
  using CupAction = action::ApproachCup;
  side.left_supported = side.stall_left = true;
  const auto send_cup = [this](const std::string & name, const std::string & arm) {
    auto cup = rclcpp_action::create_client<CupAction>(node, name);
    EXPECT_TRUE(cup->wait_for_action_server(2s));
    pump();
    CupAction::Goal goal;
    goal.arm = arm;
    goal.cup_id = "cup";
    goal.execute = true;
    auto accepted = cup->async_send_goal(goal);
    wait(accepted);
    return std::make_pair(cup, accepted.get());
  };
  auto [refine_client, refined] = send_cup("/refine_cup", "left");
  ASSERT_TRUE(refined);
  auto result = refine_client->async_get_result(refined); wait(result);
  EXPECT_TRUE(result.get().result->success);
  pump();
  EXPECT_EQ(side.left_starts, 1);
  EXPECT_EQ(side.state.state, ExecutionState::Running); // The result did not wait.
  EXPECT_FALSE(send_cup("/pick_cup", "left").second);
  EXPECT_FALSE(send_cup("/approach_cup", "left").second);
  EXPECT_FALSE(send_cup("/handover_cup", "left").second);
  EXPECT_FALSE(send("initial"));
  side.stall_left = false;
  for (int i = 0; i < 50 && !manager->can_shutdown(); ++i) pump();
  EXPECT_TRUE(manager->can_shutdown());
}

// Standalone menu 5 beside a running right return: the deferred left return is left_return,
// not the place_left_return a loop demo left behind (its via is unchecked from the refine pose).
TEST_F(DemoTest, StandaloneRefineDefersTheLeftReturnNotTheDemosLastSequence) {
  using CupAction = action::ApproachCup;
  side.left_supported = side.stall = true;
  TaskManagerTestAccess::start_right_return(*manager, "place_left_return");
  auto refine = rclcpp_action::create_client<CupAction>(node, "/refine_cup");
  ASSERT_TRUE(refine->wait_for_action_server(2s));
  pump();
  CupAction::Goal goal;
  goal.arm = "left";
  goal.cup_id = "cup";
  goal.execute = true;
  auto accepted = refine->async_send_goal(goal); wait(accepted);
  ASSERT_TRUE(accepted.get());
  auto result = refine->async_get_result(accepted.get()); wait(result);
  EXPECT_TRUE(result.get().result->success);
  pump();
  EXPECT_EQ(side.left_starts, 0); // Deferred behind the right return.
  side.stall = false;
  for (int i = 0; i < 50 && side.left_starts == 0; ++i) pump();
  EXPECT_EQ(side.order, (std::vector<std::string>{"right_return", "left_return"}));
}
} // namespace
} // namespace demo_1f

// Behaviors no earlier test pinned down; kept fixed before the TaskManager refactoring.
namespace demo_1f {
namespace {
// A manual motion moves the arms away from the saved checkpoint: no resume after it.
class DemoCheckpointTest : public DemoTest {
protected:
  void SetUp() override {
    DemoTest::SetUp();
    auto goal = send("pick"); ASSERT_TRUE(goal);
    auto result = client->async_get_result(goal); wait(result);
    ASSERT_TRUE(result.get().result->can_resume);
  }
  template <class Action> void run_manual(const std::string & name,
      const typename Action::Goal & request) {
    auto manual = rclcpp_action::create_client<Action>(node, name);
    ASSERT_TRUE(manual->wait_for_action_server(2s));
    auto accepted = manual->async_send_goal(request); wait(accepted);
    ASSERT_TRUE(accepted.get());
    auto result = manual->async_get_result(accepted.get()); wait(result);
    EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::SUCCEEDED);
    for (int i = 0; i < 50 && !manager->can_shutdown(); ++i) pump();
    ASSERT_TRUE(manager->can_shutdown()); // Idle: only the checkpoint can refuse the resume.
  }
};

// What the demo and the standalone cup actions share: the cup modules and the right return.
class DemoCupBoundaryTest : public DemoTest {};

TEST_F(DemoCupBoundaryTest, ALeftArmBackSequenceIsRefusedForTheActionAndTheDemo) {
  handover_back->back_return = "left_return";
  auto manual = rclcpp_action::create_client<action::ApproachCup>(node, "/handover_cup_back");
  ASSERT_TRUE(manual->wait_for_action_server(2s));
  action::ApproachCup::Goal request;
  request.arm = "right";
  request.cup_id = "cup";
  request.execute = true;
  auto accepted = manual->async_send_goal(request); wait(accepted);
  EXPECT_FALSE(accepted.get());
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().result->error_code, "NOT_READY");
  EXPECT_EQ(result.get().result->message,
      "Cup handover back requires a right-arm side sequence: left_return");
  EXPECT_EQ(result.get().result->last_completed_stage, "POUR_CUP");
  EXPECT_EQ(handover_back->runs, 0);
}

TEST_F(DemoCupBoundaryTest, TheDemoPublishesItsCupStagesTarget) {
  std::string frame;
  auto subscription = node->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/demo_task_test/approach_target", rclcpp::QoS(1).transient_local(),
      [&frame](geometry_msgs::msg::PoseStamped::ConstSharedPtr target) {
        frame = target->header.frame_id;
      });
  approach->target_frame = "base_link";
  approach->stall = true;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 1000 && frame.empty(); ++i) pump();
  EXPECT_EQ(frame, "base_link");
  approach->stall = false;
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
}

TEST_F(DemoCupBoundaryTest, ANewDemoForgetsTheCupStageAnEarlierOneFailedIn) {
  approach->failures = 3; // The run and both retries.
  auto failed = send(); ASSERT_TRUE(failed);
  auto result = client->async_get_result(failed); wait(result);
  ASSERT_FALSE(result.get().result->success);
  executor.stall = true;
  const auto executed = executor.executed.size();
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 200 && executor.executed.size() == executed; ++i) pump();
  for (int i = 0; i < 30; ++i) pump();
  EXPECT_EQ(TaskManagerTestAccess::stage(*manager), "INITIALIZE_ROBOT");
  EXPECT_EQ(TaskManagerTestAccess::detail(*manager), "Starting INITIALIZE_ROBOT");
  executor.stall = false;
  auto finished = client->async_get_result(goal); wait(finished);
  EXPECT_TRUE(finished.get().result->success);
}

TEST_F(DemoCheckpointTest, TheCheckpointResumesWithoutAManualMotion) {
  EXPECT_TRUE(send("resume"));
}

TEST_F(DemoCheckpointTest, AManualHandoverDropsTheCheckpoint) {
  action::Handover::Goal request;
  request.direction = "right_to_left";
  run_manual<action::Handover>("/handover", request);
  EXPECT_FALSE(send("resume"));
}

TEST_F(DemoCheckpointTest, AManualCupActionDropsTheCheckpoint) {
  action::ApproachCup::Goal request;
  request.arm = "left";
  request.cup_id = "cup";
  request.execute = true;
  run_manual<action::ApproachCup>("/pick_cup", request);
  EXPECT_FALSE(send("resume"));
}

class DemoBaselineTest : public DemoTest {
protected:
  std_srvs::srv::Trigger::Response::SharedPtr trigger(const std::string & name) {
    auto service = node->create_client<std_srvs::srv::Trigger>(name);
    if (!service->wait_for_service(2s)) {
      ADD_FAILURE() << name << " unavailable";
      return nullptr;
    }
    auto future =
        service->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>()).future.share();
    wait(future);
    return future.get();
  }
};

// What the demo and the rest of TaskManager ask of each other (refactoring Phase 4d-2).
class DemoBoundaryTest : public DemoBaselineTest {
protected:
  rclcpp_action::ClientGoalHandle<action::ApproachCup>::SharedPtr send_refine() {
    refine_client = rclcpp_action::create_client<action::ApproachCup>(node, "/refine_cup");
    if (!refine_client->wait_for_action_server(2s)) return nullptr;
    pump();
    action::ApproachCup::Goal request;
    request.arm = "left";
    request.cup_id = "cup";
    request.execute = true;
    auto accepted = refine_client->async_send_goal(request); wait(accepted);
    return accepted.get();
  }
  // A demo inside INITIALIZE_ROBOT, with every message so far delivered and the timer stopped.
  rclcpp_action::ClientGoalHandle<Demo>::SharedPtr hold_initialize() {
    executor.stall = true;
    const auto executed = executor.executed.size();
    auto goal = send_watched("initial");
    for (int i = 0; i < 500 && executor.executed.size() == executed; ++i) pump();
    TaskManagerTestAccess::stop_timer(*manager);
    for (int i = 0; i < 20; ++i) pump();
    return goal;
  }
  rclcpp_action::Client<action::ApproachCup>::SharedPtr refine_client;
};

TEST_F(DemoBoundaryTest, AStandaloneCupActionRefusesTheDemoAndTheReset) {
  refine->stall = true;
  auto running = send_refine(); ASSERT_TRUE(running);
  EXPECT_FALSE(send());
  auto reset = trigger("/demo_task_test/reset_demo"); ASSERT_TRUE(reset);
  EXPECT_FALSE(reset->success);
  refine->stall = false;
  auto result = refine_client->async_get_result(running); wait(result);
  EXPECT_TRUE(result.get().result->success);
  reset = trigger("/demo_task_test/reset_demo"); ASSERT_TRUE(reset);
  EXPECT_TRUE(reset->success);
  EXPECT_TRUE(send());
}

TEST_F(DemoBoundaryTest, AnotherModulesUnconfirmedStateStopsTheRetry) {
  approach->failures = 1; // CUP_NOT_FOUND: retried otherwise.
  auto goal = send(); ASSERT_TRUE(goal);
  pour->blocks = true;
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().result->error_code, "CUP_NOT_FOUND");
  EXPECT_FALSE(result.get().result->can_resume);
  EXPECT_EQ(approach->runs, 1);
}

TEST_F(DemoBoundaryTest, TheDemosEndPublishesTheStatusAtOnce) {
  auto goal = hold_initialize(); ASSERT_TRUE(goal);
  std::string state;
  auto subscription = node->create_subscription<msg::DemoStatus>("/demo_task_test/status",
      rclcpp::QoS(1).transient_local(),
      [&state](msg::DemoStatus::ConstSharedPtr status) { state = status->task_state; });
  for (int i = 0; i < 500 && state.empty(); ++i) pump(); // The last status before the end.
  ASSERT_NE(state, "SUCCEEDED");
  executor.stall = false;
  for (int i = 0; i < 20; ++i) TaskManagerTestAccess::tick_demo(*manager);
  for (int i = 0; i < 500 && state != "SUCCEEDED"; ++i) pump();
  EXPECT_EQ(state, "SUCCEEDED");
}

TEST_F(DemoBoundaryTest, TheFeedbackSharesTheStatusPeriod) {
  auto goal = hold_initialize(); ASSERT_TRUE(goal);
  const auto seen = feedback_seen.size();
  TaskManagerTestAccess::published(*manager, 0ms);
  for (int i = 0; i < 5; ++i) TaskManagerTestAccess::tick_demo(*manager);
  for (int i = 0; i < 50; ++i) pump();
  EXPECT_EQ(feedback_seen.size(), seen);
  TaskManagerTestAccess::published(*manager, 1000ms);
  TaskManagerTestAccess::tick_demo(*manager);
  for (int i = 0; i < 500 && feedback_seen.size() == seen; ++i) pump();
  EXPECT_EQ(feedback_seen.size(), seen + 1);
}

TEST_F(DemoBoundaryTest, AFaultedDemoStillHoldsTheShutdownUntilItsResult) {
  approach->stall = true;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 500 && approach->runs == 0; ++i) pump();
  for (int i = 0; i < 20; ++i) pump(); // The right return beside it arrives.
  ASSERT_EQ(approach->runs, 1);
  TaskManagerTestAccess::latch(*manager, "STOP_UNCONFIRMED", "test fault");
  EXPECT_FALSE(manager->can_shutdown());
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  for (int i = 0; i < 100 && !manager->can_shutdown(); ++i) pump();
  EXPECT_TRUE(manager->can_shutdown());
}

class DemoBoundaryNoLeftReturnTest : public DemoBoundaryTest {
protected:
  void SetUp() override {
    left_return = false;
    DemoBoundaryTest::SetUp();
  }
};

TEST_F(DemoBoundaryNoLeftReturnTest, AStandaloneRefineLeavesTheLeftArm) {
  side.left_supported = true;
  auto running = send_refine(); ASSERT_TRUE(running);
  auto result = refine_client->async_get_result(running); wait(result);
  EXPECT_TRUE(result.get().result->success);
  for (int i = 0; i < 50; ++i) pump();
  EXPECT_EQ(side.left_starts, 0);
}

// An unconfirmed main stop refuses the demo whatever code the motion ended with: the pick backend
// moves the right arm without checking the left one.
class DemoBoundaryStopTest : public ContinuousHandoverTest {
protected:
  // The left retreat runs beside the sent right return and does not end by itself.
  bool left_retreat_running() {
    executor.on_tick = [this] { if (ran("left_retreat")) executor.stall = true; };
    if (!until([this] { return side.starts == 1; })) return false;
    side.state.motion_sent = true;
    return until([this] { return ran("left_retreat"); });
  }
  void lose_the_main_stop() {
    executor.state = {ExecutionState::StopUnconfirmed, "STOP_UNCONFIRMED",
        "test stop not confirmed", {}, {}};
  }
  std_srvs::srv::Trigger::Response::SharedPtr reset_demo() {
    auto service = node->create_client<std_srvs::srv::Trigger>("/demo_task_test/reset_demo");
    EXPECT_TRUE(service->wait_for_service(2s));
    auto future =
        service->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>()).future.share();
    wait(future);
    return future.get();
  }
  void expect_demo_refused() {
    const int before = picks;
    for (const std::string command : {"pick", "start"}) {
      ::testing::internal::CaptureStderr();
      const bool accepted = send(command) != nullptr;
      const auto log = ::testing::internal::GetCapturedStderr();
      EXPECT_FALSE(accepted) << command;
      EXPECT_NE(log.find("Rejected demo: An arm's stop is unconfirmed"), std::string::npos) << log;
      EXPECT_NE(log.find("restart this node"), std::string::npos) << log;
    }
    const auto reset = reset_demo();
    EXPECT_FALSE(reset->success);
    EXPECT_NE(reset->message.find("restart this node"), std::string::npos) << reset->message;
    for (int i = 0; i < 50; ++i) pump();
    EXPECT_EQ(picks, before);
  }
};

TEST_F(DemoBoundaryStopTest, AStandaloneHandoverWithoutAConfirmedStopRefusesTheDemo) {
  auto goal = send_handover(); ASSERT_TRUE(goal);
  ASSERT_TRUE(left_retreat_running());
  side.state.state = ExecutionState::Succeeded;
  lose_the_main_stop();
  auto result = manual->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().result->error_code, "STOP_UNCONFIRMED");
  expect_demo_refused();
}

TEST_F(DemoBoundaryStopTest, AnUnconfirmedStopBehindASideFailureRefusesTheDemo) {
  auto goal = send(); ASSERT_TRUE(goal);
  ASSERT_TRUE(left_retreat_running());
  lose_the_main_stop();
  side.fail(false);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().result->error_code, "SIDE_ARM_FAILED"); // Known limit: hides the stop.
  EXPECT_FALSE(result.get().result->can_resume);
  expect_demo_refused();
}

TEST_F(DemoBoundaryStopTest, AConfirmedCancelStillAcceptsThePick) {
  auto goal = send_handover(); ASSERT_TRUE(goal);
  ASSERT_TRUE(left_retreat_running());
  auto cancel = manual->async_cancel_goal(goal); wait(cancel);
  auto result = manual->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  ASSERT_EQ(executor.state.state, ExecutionState::Cancelled);
  EXPECT_TRUE(reset_demo()->success);
  auto pick = send("pick"); ASSERT_TRUE(pick);
  auto picked = client->async_get_result(pick); wait(picked);
  EXPECT_TRUE(picked.get().result->success) << picked.get().result->message;
  EXPECT_EQ(picks, 1);
}

class DemoBoundaryNoExecutorTest : public DemoBoundaryTest {
protected:
  void SetUp() override {
    with_executor = false;
    DemoBoundaryTest::SetUp();
  }
};

TEST_F(DemoBoundaryNoExecutorTest, TheDemoWorksWithoutAnExecutorPort) {
  auto reset = trigger("/demo_task_test/reset_demo"); ASSERT_TRUE(reset);
  EXPECT_TRUE(reset->success) << reset->message;
  auto goal = send("pick"); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success) << result.get().result->message;
}

TEST_F(DemoBaselineTest, ResetDemoDropsTheCheckpointOnlyWhenIdleAndMovesNothing) {
  approach->failures = 3; // The run and both retries find no cup.
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  ASSERT_TRUE(result.get().result->can_resume);
  EXPECT_EQ(result.get().result->error_code, "CUP_NOT_FOUND");
  EXPECT_EQ(context->snapshot().task_state, "WAITING_FOR_OPERATOR");
  const auto executed = executor.executed;
  const auto starts = side.starts;
  auto reset = trigger("/demo_task_test/reset_demo"); ASSERT_TRUE(reset);
  EXPECT_TRUE(reset->success) << reset->message;
  EXPECT_EQ(context->snapshot().task_state, "IDLE");
  EXPECT_FALSE(send("resume"));
  EXPECT_EQ(executor.executed, executed);
  EXPECT_EQ(side.starts, starts);
  EXPECT_EQ(approach->runs, 3);
  executor.stall = true; // A running demo refuses the reset.
  auto running = send(); ASSERT_TRUE(running);
  for (int i = 0; i < 50 && executor.executed.size() == executed.size(); ++i) pump();
  reset = trigger("/demo_task_test/reset_demo"); ASSERT_TRUE(reset);
  EXPECT_FALSE(reset->success);
  auto cancel = client->async_cancel_goal(running); wait(cancel);
  auto cancelled = client->async_get_result(running); wait(cancelled);
  EXPECT_EQ(cancelled.get().code, rclcpp_action::ResultCode::CANCELED);
}

TEST_F(DemoBaselineTest, UnknownCommandAndResumeWithoutCheckpointAreRejected) {
  EXPECT_FALSE(send("bogus"));
  EXPECT_FALSE(send(""));
  EXPECT_FALSE(send("resume"));
  EXPECT_TRUE(executor.executed.empty());
  EXPECT_EQ(picks, 0);
  auto goal = send(); ASSERT_TRUE(goal); // Rejections leave nothing behind.
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
}

TEST_F(DemoBaselineTest, StopAfterCycleIsRefusedWithoutALoopDemo) {
  auto idle = trigger("/demo_task_test/stop_after_cycle"); ASSERT_TRUE(idle);
  EXPECT_FALSE(idle->success);
  executor.stall = true;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 50 && executor.executed.empty(); ++i) pump();
  auto running = trigger("/demo_task_test/stop_after_cycle"); ASSERT_TRUE(running);
  EXPECT_FALSE(running->success);
  auto cancel = client->async_cancel_goal(goal); wait(cancel);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
}

TEST_F(DemoBaselineTest, SceneUnconfirmedStageFailureLatchesTheFault) {
  approach->failures = 1;
  approach->failure = "SCENE_UNCONFIRMED";
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  EXPECT_EQ(result.get().result->error_code, "SCENE_UNCONFIRMED");
  EXPECT_FALSE(result.get().result->can_resume);
  EXPECT_EQ(result.get().result->last_completed_stage, "HANDOVER");
  EXPECT_TRUE(manager->demo_faulted());
  EXPECT_EQ(approach->runs, 1); // Never retried.
  EXPECT_EQ(refine->runs, 0);
  EXPECT_FALSE(send());
  EXPECT_FALSE(send("initial"));
}

// Fault shutdown: a right return still Running or Cancelling holds it until its stop ends.
class DemoFaultShutdownTest : public DemoBaselineTest {
protected:
  // APPROACH_CUP latches SCENE_UNCONFIRMED beside a right return whose stop has not started.
  void fault_beside_the_running_return() {
    approach->failures = 1;
    approach->failure = "SCENE_UNCONFIRMED";
    side.stall = side.ignore_cancel = true;
    auto goal = send(); ASSERT_TRUE(goal);
    auto result = client->async_get_result(goal); wait(result);
    EXPECT_EQ(result.get().result->error_code, "SCENE_UNCONFIRMED");
    ASSERT_TRUE(manager->demo_faulted());
    ASSERT_EQ(side.state.state, ExecutionState::Running);
    starts = side.starts;
    manager->request_shutdown();
    const int cancels = side.cancels;
    for (int i = 0; i < 20; ++i) pump();
    EXPECT_GT(side.cancels, cancels); // The latched fault keeps requesting the stop.
    EXPECT_FALSE(manager->can_shutdown());
    side.ignore_cancel = false;
    side.cancel_stalls = true;
    for (int i = 0; i < 50 && side.state.state == ExecutionState::Running; ++i) pump();
    ASSERT_EQ(side.state.state, ExecutionState::Cancelling);
    for (int i = 0; i < 20; ++i) pump();
    EXPECT_FALSE(manager->can_shutdown());
    EXPECT_EQ(side.starts, starts);
  }
  int starts = 0;
};

TEST_F(DemoFaultShutdownTest, ConfirmedStopAllowsTheShutdownAndKeepsTheFault) {
  fault_beside_the_running_return();
  side.state.state = ExecutionState::Cancelled;
  for (int i = 0; i < 20; ++i) pump();
  EXPECT_TRUE(manager->can_shutdown());
  EXPECT_TRUE(manager->demo_faulted());
  EXPECT_EQ(manager->fault_cause().rfind("SCENE_UNCONFIRMED: ", 0), 0u) << manager->fault_cause();
  EXPECT_EQ(manager->fault_cause().find("; then "), std::string::npos) << manager->fault_cause();
  EXPECT_FALSE(send("resume"));
  EXPECT_EQ(side.starts, starts);
}

TEST_F(DemoFaultShutdownTest, UnconfirmedStopAllowsTheShutdownAndKeepsBothCauses) {
  fault_beside_the_running_return();
  // The executor's cancel_timeout ran out.
  side.state.state = ExecutionState::StopUnconfirmed;
  side.state.code = "STOP_UNCONFIRMED";
  side.state.detail = "test stop not confirmed";
  for (int i = 0; i < 50 && manager->fault_cause().find("; then ") == std::string::npos; ++i) pump();
  EXPECT_TRUE(manager->can_shutdown());
  EXPECT_TRUE(manager->demo_faulted());
  const auto cause = manager->fault_cause();
  EXPECT_EQ(cause.rfind("SCENE_UNCONFIRMED: ", 0), 0u) << cause; // The first cause stays first.
  EXPECT_NE(cause.find("; then STOP_UNCONFIRMED: right arm return STOP_UNCONFIRMED: "
      "test stop not confirmed"), std::string::npos) << cause;
  for (int i = 0; i < 20; ++i) pump();
  EXPECT_EQ(manager->fault_cause(), cause); // Recorded once.
  EXPECT_EQ(side.starts, starts);
}

TEST_F(DemoFaultShutdownTest, UntrackedMainMotionIsStoppedAndHoldsTheShutdownUntilItEnds) {
  approach->failures = 1;
  approach->failure = "SCENE_UNCONFIRMED";
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  ASSERT_TRUE(manager->demo_faulted());
  // A main operation no module follows any more (a module ended on a masked side stop).
  executor.stall = executor.cancel_stalls = true;
  executor.state.state = ExecutionState::Running;
  int ticks = 0;
  executor.on_tick = [&ticks] { ++ticks; };
  for (int i = 0; i < 50 && executor.state.state == ExecutionState::Running; ++i) pump();
  EXPECT_EQ(executor.state.state, ExecutionState::Cancelling); // The latched fault stops it.
  manager->request_shutdown();
  const int before = ticks;
  for (int i = 0; i < 20; ++i) pump();
  EXPECT_GT(ticks, before); // Ticked toward its own cancel_timeout while nothing else does.
  EXPECT_FALSE(manager->can_shutdown());
  executor.state.state = ExecutionState::StopUnconfirmed; // cancel_timeout ran out.
  EXPECT_TRUE(manager->can_shutdown());
  EXPECT_TRUE(manager->demo_faulted());
  executor.on_tick = nullptr;
}

TEST_F(DemoBaselineTest, AStageSuccessStartsTheNextStageOnlyOnALaterTick) {
  approach->stall = true;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 200 && approach->runs == 0; ++i) pump();
  ASSERT_EQ(approach->runs, 1);
  approach->stall = false; // No pump below: each call is exactly one demo tick.
  TaskManagerTestAccess::tick_demo(*manager);
  EXPECT_EQ(TaskManagerTestAccess::stage(*manager), "REFINE_CUP");
  EXPECT_EQ(refine->runs, 0);
  TaskManagerTestAccess::tick_demo(*manager);
  EXPECT_EQ(refine->runs, 1);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success) << result.get().result->message;
}

TEST_F(DemoBaselineTest, FaultCausesAreComparedWhole) {
  TaskManagerTestAccess::latch(*manager, "STOP_UNCONFIRMED", "right arm return stopped late");
  TaskManagerTestAccess::latch(*manager, "STOP_UNCONFIRMED", "right arm return stopped late");
  EXPECT_EQ(manager->fault_cause(), "STOP_UNCONFIRMED: right arm return stopped late");
  // Part of the first cause, yet a cause of its own.
  TaskManagerTestAccess::latch(*manager, "STOP_UNCONFIRMED", "right arm return stopped");
  EXPECT_EQ(manager->fault_cause(), "STOP_UNCONFIRMED: right arm return stopped late; "
      "then STOP_UNCONFIRMED: right arm return stopped");
}

TEST_F(DemoBaselineTest, ShutdownDuringThePickCancelsItAndWaitsForTheDemoToEnd) {
  stall_pick = true; // Unlike the cup modules, the pick request is cancelled only through the demo.
  auto goal = send(); ASSERT_TRUE(goal);
  ASSERT_TRUE(stalled_pick());
  manager->request_shutdown();
  EXPECT_FALSE(manager->can_shutdown()); // The demo goal still has to end.
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  EXPECT_EQ(result.get().result->error_code, "CANCELLED");
  EXPECT_FALSE(result.get().result->can_resume);
  EXPECT_EQ(cancelled_pick_ids.size(), 1u);
  EXPECT_EQ(approach->runs, 0);
  EXPECT_FALSE(manager->demo_faulted());
  EXPECT_TRUE(manager->can_shutdown());
  EXPECT_FALSE(send("initial"));
}

// demo.cells_per_basket = 2: the cup section follows the second round without a basket check.
class DemoCountedCellsTest : public DemoBaselineTest {
protected:
  void SetUp() override {
    cells_per_basket = 2;
    DemoTest::SetUp();
  }
};

TEST_F(DemoCountedCellsTest, CupSectionFollowsTheCountedRoundsWithoutABasketCheck) {
  cells = 5;
  basket_seen = false; // A basket check would stop with BASKET_UNKNOWN.
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success) << result.get().result->message;
  EXPECT_EQ(picks, 2); // No third, empty-basket pick.
  EXPECT_EQ(executor.executed, (std::vector<std::string>{
      "initial_test", "handover_test", "handover_test", "initial_test"}));
  EXPECT_EQ(refine->runs, 2);
  EXPECT_EQ(pick_cup->runs, 1);
  EXPECT_EQ(place->runs, 1);
  EXPECT_EQ(result.get().result->last_completed_stage, "RETURN_INITIAL");
}

TEST_F(DemoCountedCellsTest, AChangedCellCountStartsWithTheNextCycle) {
  cells = 5;
  int pours = 0; // Pours allowed to finish.
  pour->may_finish = [&] { return pour->runs <= pours; };
  const auto reach_pour = [this](int run) {
    const auto end = std::chrono::steady_clock::now() + 5s;
    while (pour->runs < run && std::chrono::steady_clock::now() < end) pump();
    return pour->runs == run;
  };
  auto goal = send("loop"); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal);
  // Changed inside cycle 1, before its rounds are done.
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("demo.cells_per_basket", 11)).successful); // max_cell_rounds 10.
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("demo.cells_per_basket", -1)).successful);
  ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("demo.cells_per_basket", 1)).successful);
  ASSERT_TRUE(reach_pour(1));
  EXPECT_EQ(picks, 2);
  auto status = TaskManagerTestAccess::progress(*manager);
  EXPECT_EQ(status.loop_cycle, 1u);
  EXPECT_EQ(status.cells_per_cycle, 2u);
  const auto first_elapsed = status.loop_elapsed;
  pours = 1;
  ASSERT_TRUE(reach_pour(2));
  EXPECT_EQ(picks, 3);
  status = TaskManagerTestAccess::progress(*manager);
  EXPECT_EQ(status.loop_cycle, 2u);
  EXPECT_EQ(status.cells_per_cycle, 1u);
  EXPECT_GT(status.loop_elapsed, first_elapsed); // Not restarted by the new cycle.
  auto cancel = client->async_cancel_goal(goal); wait(cancel);
  wait(result);
}

// demo.pick_timeout = 0.3 s.
class DemoPickTimeoutTest : public DemoBaselineTest {
protected:
  void SetUp() override {
    pick_timeout = .3;
    DemoTest::SetUp();
  }
};

TEST_F(DemoPickTimeoutTest, TimeoutCancelsTheStalledPickAndEndsWithoutResume) {
  stall_pick = true;
  auto goal = send("pick"); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_FALSE(result.get().result->success);
  EXPECT_EQ(result.get().result->error_code, "CANCELLED");
  EXPECT_FALSE(result.get().result->can_resume);
  EXPECT_EQ(picks, 1);
  EXPECT_EQ(cancelled_pick_ids.size(), 1u);
  EXPECT_FALSE(manager->demo_faulted());
  EXPECT_TRUE(manager->can_shutdown());
}

// demo.retry_delay = 0.8 s: the retry wait spans several 0.2 s feedback periods.
class DemoFeedbackTest : public DemoBaselineTest {
protected:
  void SetUp() override {
    retry_delay = .8;
    DemoTest::SetUp();
  }
};

TEST_F(DemoFeedbackTest, FeedbackNamesTheStageRoundRetryAndRecoveryWait) {
  approach->failures = 1;
  auto goal = send_watched(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal);
  ASSERT_TRUE(reach_detail("Retry 1: test failure"));
  // Feedback keeps coming while the retry wait lasts; APPROACH_CUP has not run again.
  const int during = feedback_while(500ms, [this] { return approach->runs == 1; },
      [](const SeenFeedback & item) {
        return item.stage == "APPROACH_CUP" && item.phase == "RECOVERY_WAIT" && item.retries == 1 &&
               item.detail == "Round 1: Retry 1: test failure";
      });
  EXPECT_GE(during, 2);
  wait(result);
  ASSERT_TRUE(result.get().result->success);
  const std::vector<std::string> order = {"INITIALIZE_ROBOT", "PICK_DYNAMIXEL", "HANDOVER",
      "APPROACH_CUP", "REFINE_CUP", "PICK_DYNAMIXEL", "PICK_CUP", "HANDOVER_CUP", "POUR_CUP",
      "HANDOVER_CUP_BACK", "PLACE_CUP", "RETURN_INITIAL"};
  size_t next = 0;
  for (const auto & item : feedback_seen) {
    const bool cell = item.stage == "PICK_DYNAMIXEL" || item.stage == "HANDOVER" ||
                      item.stage == "APPROACH_CUP" || item.stage == "REFINE_CUP";
    EXPECT_EQ(item.detail.rfind("Round ", 0) == 0, cell) << item.stage << ": " << item.detail;
    // The count stays until the retried stage succeeds.
    if (item.stage != "APPROACH_CUP") {
      EXPECT_EQ(item.retries, 0) << item.stage;
    }
    while (next < order.size() && order[next] != item.stage) ++next;
    EXPECT_LT(next, order.size()) << "out of order: " << item.stage;
  }
}
} // namespace
} // namespace demo_1f

// Phase 0.5: feedback during waits, and the fault latch stopping every new motion.
namespace demo_1f {
namespace {
long initial_runs(const Executor & executor) {
  return std::count(executor.executed.begin(), executor.executed.end(), "initial_test");
}

TEST_F(DemoBaselineTest, FeedbackContinuesWhileThePickWaitsForTheRightReturn) {
  cells = 2;
  side.stall = true; // Round 1's right return never arrives until released below.
  auto goal = send_watched(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal);
  ASSERT_TRUE(reach_detail("Waiting for the right arm return before PICK_DYNAMIXEL"));
  const int during = feedback_while(700ms, [this] { return picks == 1; },
      [](const SeenFeedback & item) {
        return item.stage == "PICK_DYNAMIXEL" &&
               item.detail == "Round 2: Waiting for the right arm return before PICK_DYNAMIXEL";
      });
  EXPECT_GE(during, 2);
  side.stall = false;
  wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(picks, 3);
}

TEST_F(DemoDeferredReleaseTest, FeedbackContinuesWhileThePickWaitsForTheReleaseResponse) {
  cells = 2;
  refine->may_finish = [this] { return refine->runs > 1 || early_picks >= 1; };
  auto goal = send_watched(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal);
  ASSERT_TRUE(reach_detail("Waiting for previous pick release processing confirmation"));
  ASSERT_TRUE(delayed_release_header && delayed_release_response);
  const int during = feedback_while(700ms, [this] { return picks == 2; },
      [](const SeenFeedback & item) {
        return item.stage == "PICK_DYNAMIXEL" &&
               item.detail == "Round 3: Waiting for previous pick release processing confirmation";
      });
  EXPECT_GE(during, 2);
  EXPECT_FALSE(manager->demo_faulted()); // Still inside the 5 s release limit.
  release_service->send_response(*delayed_release_header, *delayed_release_response);
  wait(result);
  EXPECT_TRUE(result.get().result->success) << result.get().result->message;
  EXPECT_EQ(picks, 3);
}

TEST_F(DemoBaselineTest, ReturnInitialWaitsForATurningHeadAndReportsIt) {
  place->may_finish = [this] {
    head_velocity = .1; // The head is still turning when RETURN_INITIAL is due.
    return true;
  };
  auto goal = send_watched(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal);
  ASSERT_TRUE(reach_detail("Waiting for the head to stop before RETURN_INITIAL"));
  const int cancels = head.cancels;
  const int during = feedback_while(500ms, [this] { return initial_runs(executor) == 1; },
      [](const SeenFeedback & item) {
        return item.stage == "RETURN_INITIAL" &&
               item.detail == "Waiting for the head to stop before RETURN_INITIAL";
      });
  EXPECT_GE(during, 2);
  EXPECT_GE(cancels, 2); // INITIALIZE_ROBOT's cancel and the one that stops the turning head.
  place->may_finish = nullptr;
  head_velocity = 0;
  wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(initial_runs(executor), 2);
}

// A fault with a live prepared pick: the demo waits for that pick's stop, and an operator
// cancel meanwhile ends it as cancelled without losing the fault.
TEST_F(DemoPrepareTest, FaultWithAPreparedPickWaitsForItsStopAndACancelKeepsTheFault) {
  cells = 2;
  manual_cancel = true;
  refine->failures = 1;
  refine->failure = "SCENE_UNCONFIRMED";
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal);
  for (int i = 0; i < 1000 && !(held_pick && held_pick->is_canceling()); ++i) pump();
  ASSERT_TRUE(held_pick && held_pick->is_canceling());
  const auto request = TaskManagerTestAccess::current(*manager);
  ASSERT_TRUE(request && request->handle);
  EXPECT_TRUE(manager->demo_faulted());
  for (int i = 0; i < 50; ++i) pump();
  EXPECT_NE(result.wait_for(0s), std::future_status::ready); // Waits for the pick's final result.
  auto cancel = client->async_cancel_goal(goal); wait(cancel);
  finish_held_cancel();
  wait(result);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(result.get().result->error_code, "SCENE_UNCONFIRMED");
  EXPECT_FALSE(result.get().result->can_resume);
  ASSERT_TRUE(request->result);
  EXPECT_TRUE(request->result->stop_confirmed);
  EXPECT_EQ(cancelled_pick_ids.size(), 1u);
  EXPECT_EQ(picks, 2);
  EXPECT_EQ(pick_cup->runs, 0);
  EXPECT_EQ(handovers(executor), 1);
  EXPECT_TRUE(manager->demo_faulted());
  EXPECT_FALSE(send("start"));
  EXPECT_FALSE(send("resume"));
  EXPECT_TRUE(manager->can_shutdown());
}

// Prepared pick with a deferred release response and demo.cells_per_basket = 2: round 2's
// release is processed but never answered while its last REFINE_CUP runs.
class DemoLongReleaseFaultTest : public DemoDeferredReleaseTest {
protected:
  void SetUp() override {
    cells_per_basket = 2;
    DemoDeferredReleaseTest::SetUp();
  }
  // Round 2's REFINE_CUP is running and the release timeout has latched the fault.
  TaskManagerTestAccess::Request reach_release_fault() {
    const auto ready = std::chrono::steady_clock::now() + 4s;
    while ((!delayed_release_response || refine->runs < 2) && std::chrono::steady_clock::now() < ready) {
      pump();
      if (delayed_release_response && on_release) on_release();
    }
    EXPECT_EQ(refine->runs, 2);
    EXPECT_TRUE(delayed_release_response && delayed_release_response->success);
    auto request = TaskManagerTestAccess::current(*manager);
    EXPECT_TRUE(request && request->result && request->result->stop_confirmed);
    const auto fault = std::chrono::steady_clock::now() + 6s;
    while (!manager->demo_faulted() && std::chrono::steady_clock::now() < fault) pump();
    EXPECT_TRUE(manager->demo_faulted());
    EXPECT_TRUE(request && request->release_timed_out);
    return request;
  }
  std::function<void()> on_release; // Runs once the release was processed (round 2's pick).
  bool finish_refine = false;
};

TEST_F(DemoLongReleaseFaultTest, ReleaseTimeoutDuringTheLastRefineStartsNothingAndNeverSucceeds) {
  cells = 2;
  side.left_supported = true;
  refine->may_finish = [this] { return refine->runs == 1 ? early_picks == 1 : finish_refine; };
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal);
  const auto request = reach_release_fault();
  ASSERT_TRUE(request);
  const auto left_starts = side.left_starts, side_starts = side.starts;
  const auto executed = executor.executed;
  const auto head_commands = head.commands;
  const int pick_count = picks;
  finish_refine = true; // Even a REFINE_CUP success reported now must not continue the demo.
  wait(result);
  EXPECT_FALSE(result.get().result->success);
  EXPECT_EQ(result.get().result->error_code, "PICK_RELEASE_FAILED");
  EXPECT_NE(result.get().result->message.find("Pick release unanswered for 5 s"), std::string::npos)
      << result.get().result->message;
  EXPECT_FALSE(result.get().result->can_resume);
  EXPECT_EQ(result.get().result->last_completed_stage, "APPROACH_CUP");
  EXPECT_EQ(side.left_starts, left_starts);
  EXPECT_EQ(side.starts, side_starts);
  EXPECT_EQ(pick_cup->runs, 0);
  EXPECT_EQ(handover_cup->runs, 0);
  EXPECT_EQ(picks, pick_count);
  EXPECT_EQ(executor.executed, executed);
  EXPECT_EQ(head.commands, head_commands);
  EXPECT_FALSE(refine->running());
  EXPECT_EQ(refine->result().state, "CANCELLED"); // The running stage got its stop request.
  EXPECT_TRUE(manager->can_shutdown()); // The unanswered release does not hold a faulted shutdown.
  // The late response settles the request but keeps the fault and its cause.
  release_service->send_response(*delayed_release_header, *delayed_release_response);
  for (int i = 0; i < 500 && !request->release_response_received; ++i) pump();
  ASSERT_TRUE(request->release_response_received);
  EXPECT_TRUE(request->release_timed_out);
  EXPECT_EQ(request->release_error, "Pick release unanswered for 5 s");
  EXPECT_TRUE(manager->demo_faulted());
  for (const std::string command : {"start", "resume", "initial", "pick", "loop"}) {
    EXPECT_FALSE(send(command)) << command;
  }
  EXPECT_EQ(side.left_starts, left_starts);
  EXPECT_TRUE(manager->can_shutdown());
  manager->request_shutdown();
  EXPECT_TRUE(manager->can_shutdown());
}

TEST_F(DemoLongReleaseFaultTest, ReleaseTimeoutCancelsTheRunningRightReturnAndStartsNoOther) {
  cells = 2;
  refine->may_finish = [this] { return refine->runs == 1 ? early_picks == 1 : finish_refine; };
  on_release = [this] { side.stall = side.cancel_stalls = true; }; // Round 2's right return.
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal);
  ASSERT_TRUE(reach_release_fault());
  wait(result);
  EXPECT_FALSE(result.get().result->success);
  EXPECT_EQ(result.get().result->error_code, "PICK_RELEASE_FAILED");
  EXPECT_FALSE(result.get().result->can_resume);
  EXPECT_GE(side.cancels, 1);
  EXPECT_EQ(side.state.state, ExecutionState::Cancelling);
  EXPECT_EQ(pick_cup->runs, 0);
  for (int i = 0; i < 50; ++i) pump();
  EXPECT_EQ(side.state.state, ExecutionState::Cancelling); // Still stopping: no new start meanwhile.
  EXPECT_EQ(side.starts, 2);
  EXPECT_FALSE(send("start"));
  EXPECT_FALSE(manager->can_shutdown()); // A faulted shutdown still waits for the arm to stop.
  side.state.state = ExecutionState::Cancelled; // The right arm stop is confirmed.
  pump();
  EXPECT_TRUE(manager->can_shutdown());
  EXPECT_TRUE(manager->demo_faulted());
  EXPECT_FALSE(send("resume"));
  EXPECT_EQ(side.starts, 2);
}

// The real 10 s stop wait: its own ctest (test_demo_task_long).
class DemoLongPickCancelTest : public DemoBaselineTest {};

TEST_F(DemoLongPickCancelTest, ShutdownGivesTheCancelledPickTenSecondsNotThePickTimeout) {
  stall_pick = manual_cancel = true; // The backend never answers the cancel.
  auto goal = send(); ASSERT_TRUE(goal);
  ASSERT_TRUE(stalled_pick());
  auto result = client->async_get_result(goal);
  const auto cancelled = std::chrono::steady_clock::now();
  manager->request_shutdown(); // demo.pick_timeout stays 180 s.
  EXPECT_FALSE(manager->can_shutdown());
  const auto end = cancelled + 15s;
  while (!manager->can_shutdown() && std::chrono::steady_clock::now() < end) pump();
  const double waited = std::chrono::duration<double>(std::chrono::steady_clock::now() - cancelled).count();
  ASSERT_TRUE(manager->can_shutdown());
  EXPECT_GE(waited, 10.0);
  EXPECT_LT(waited, 12.0);
  wait(result);
  EXPECT_EQ(result.get().result->error_code, "STOP_UNCONFIRMED");
  EXPECT_NE(result.get().result->message.find("within 10 s of the cancel"), std::string::npos)
      << result.get().result->message;
  EXPECT_TRUE(manager->demo_faulted());
  EXPECT_EQ(cancelled_pick_ids.size(), 1u);
}

// demo.pick_timeout = 0.3 s.
class DemoLongPickTimeoutTest : public DemoBaselineTest {
protected:
  void SetUp() override {
    pick_timeout = .3;
    DemoTest::SetUp();
  }
};

TEST_F(DemoLongPickTimeoutTest, NoFinalResultAfterTheTimeoutLatchesAFaultThatALateStopKeeps) {
  stall_pick = manual_cancel = true; // The backend never ends the cancelled pick by itself.
  auto goal = send("pick"); ASSERT_TRUE(goal);
  ASSERT_TRUE(stalled_pick());
  const auto request = TaskManagerTestAccess::current(*manager);
  auto result = client->async_get_result(goal);
  // demo.pick_timeout plus the fixed 10 s wait for the backend's final result.
  const auto end = std::chrono::steady_clock::now() + 15s;
  while (result.wait_for(0s) != std::future_status::ready && std::chrono::steady_clock::now() < end) {
    pump();
  }
  ASSERT_EQ(result.wait_for(0s), std::future_status::ready);
  EXPECT_EQ(result.get().result->error_code, "STOP_UNCONFIRMED");
  EXPECT_FALSE(result.get().result->can_resume);
  EXPECT_EQ(cancelled_pick_ids.size(), 1u);
  EXPECT_TRUE(manager->demo_faulted());
  EXPECT_FALSE(send("pick"));
  EXPECT_FALSE(request->result);
  auto stopped = std::make_shared<Pick::Result>();
  stopped->stop_confirmed = true;
  stopped->error_code = "CANCELLED";
  pending_pick->canceled(stopped);
  pending_pick.reset();
  for (int i = 0; i < 500 && !request->result; ++i) pump();
  ASSERT_TRUE(request->result);
  EXPECT_TRUE(request->result->stop_confirmed);
  EXPECT_TRUE(manager->demo_faulted());
  for (const std::string command : {"start", "resume", "initial", "pick"}) {
    EXPECT_FALSE(send(command)) << command;
  }
  EXPECT_TRUE(manager->can_shutdown());
}

// Phase 2: PickClient callbacks. Run by test_demo_task_pick, not the default target.
class DemoPickClientTest : public DemoTest {};

TEST_F(DemoPickClientTest, LiftFeedbackPreparesTheHandoverInsideTheCallback) {
  stall_pick = true;
  auto goal = send(); ASSERT_TRUE(goal);
  ASSERT_TRUE(stalled_pick());
  ASSERT_TRUE(executor.prepared.empty());
  // The callback PickClient registers with the action client; nothing is pumped after it.
  TaskManagerTestAccess::feedback(*manager, TaskManagerTestAccess::current(*manager),
      pick_feedback("LIFT", {"right_joint"}, {.3}));
  ASSERT_EQ(executor.prepared.size(), 1u);
  EXPECT_EQ(executor.prepared_starts[0], (std::map<std::string, double>{{"right_joint", .3}}));
  stall_pick = false;
  ++cell_picks; // This stalled pick took the cell.
  auto picked = std::make_shared<Pick::Result>();
  picked->success = picked->stop_confirmed = true;
  pending_pick->succeed(picked);
  pending_pick.reset();
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(executor.prepared.size(), 1u);
}

TEST_F(DemoPickClientTest, RepeatedGoalResponseAndResultKeepTheFirst) {
  stall_pick = true;
  auto goal = send("pick"); ASSERT_TRUE(goal);
  for (int i = 0; i < 500; ++i) {
    const auto current = TaskManagerTestAccess::current(*manager);
    if (pending_pick && current && current->handle) break;
    pump();
  }
  const auto request = TaskManagerTestAccess::current(*manager);
  ASSERT_TRUE(pending_pick && request && request->handle);
  const auto handle = request->handle;
  TaskManagerTestAccess::goal_response(*manager, request, nullptr); // Not a rejection now.
  EXPECT_EQ(request->handle, handle);
  EXPECT_FALSE(request->result);
  EXPECT_FALSE(request->cancel_wanted);
  auto picked = std::make_shared<Pick::Result>();
  picked->success = picked->stop_confirmed = true;
  pending_pick->succeed(picked);
  pending_pick.reset();
  auto result = client->async_get_result(goal); wait(result);
  ASSERT_TRUE(result.get().result->success);
  ASSERT_TRUE(request->result);
  const auto first = request->result;
  const auto phase = request->phase;
  rclcpp_action::ClientGoalHandle<Pick>::WrappedResult repeated;
  repeated.code = rclcpp_action::ResultCode::ABORTED;
  repeated.result = std::make_shared<Pick::Result>(); // No confirmed stop: would latch a fault.
  repeated.result->error_code = "REPEATED_RESULT";
  TaskManagerTestAccess::result(*manager, request, repeated);
  TaskManagerTestAccess::feedback(*manager, request, pick_feedback("LIFT", {"right_joint"}, {.3}));
  EXPECT_EQ(request->result, first);
  EXPECT_TRUE(request->result->success);
  EXPECT_EQ(request->phase, phase);
  EXPECT_FALSE(manager->demo_faulted());
  EXPECT_TRUE(executor.prepared.empty());
  stall_pick = false; // Settled: the next pick may start.
  auto next = send("pick"); ASSERT_TRUE(next);
  auto next_result = client->async_get_result(next); wait(next_result);
  EXPECT_TRUE(next_result.get().result->success);
}

// Phase 4b: a cancel clears early (PickClient's cancelled hook), so the next PICK_DYNAMIXEL never
// takes over a cancelled prepared pick. Without a left return, PLACE_CUP cancels the next
// cycle's prepared pick and RETURN_INITIAL follows; the next cycle then sends its own pick.
class DemoPickClientPrepareTest : public DemoPrepareTest {};

TEST_F(DemoPickClientPrepareTest, ACancelledPreparedPickIsNotTakenOverByTheNextCycle) {
  ASSERT_FALSE(side.left_supported); // No left side return: PLACE_CUP ends in RETURN_INITIAL.
  cells = 1;
  pour->may_finish = [this] { cell_picks = 0; return true; }; // Pouring refills the basket.
  auto goal = send("loop"); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal);
  const auto end = std::chrono::steady_clock::now() + 5s;
  while (picks < 4 && result.wait_for(0s) != std::future_status::ready &&
         std::chrono::steady_clock::now() < end) pump();
  ASSERT_EQ(picks, 4) << "events: " << ::testing::PrintToString(events);
  ASSERT_EQ(cancelled_pick_ids.size(), 1u); // PLACE_CUP's prepared pick.
  const auto cancelled = observed_requests[2];
  ASSERT_TRUE(cancelled && cancelled->hold_requested);
  EXPECT_TRUE(cancelled->cancel_wanted);
  EXPECT_FALSE(cancelled->early);
  EXPECT_FALSE(cancelled->owned);
  const auto next = observed_requests[3]; // Cycle 2's own pick.
  ASSERT_TRUE(next);
  EXPECT_NE(next, cancelled);
  EXPECT_TRUE(next->owned);
  EXPECT_FALSE(next->hold_requested);
  EXPECT_EQ(place->runs, 1);
  EXPECT_EQ(initial_runs(executor), 2); // INITIALIZE_ROBOT, then RETURN_INITIAL after PLACE_CUP.
  EXPECT_EQ(result.wait_for(0s), std::future_status::timeout);
  auto cancel = client->async_cancel_goal(goal); wait(cancel);
  wait(result);
}

// Phase 5b: an empty grasp after a released prepared pick sends its recovery pick only once the
// release has its answer (the backend would refuse a new request before that).
class DemoPickClientEmptyGraspTest : public DemoGraspRecoverTest {
protected:
  void SetUp() override {
    prepare = true;
    initial_target = 0; // The right arm reports the initial pose.
    defer_release_response = true;
    DemoGraspRecoverTest::SetUp();
    refine->may_finish = [this] { return early_picks >= refine->runs; };
  }
};

TEST_F(DemoPickClientEmptyGraspTest, ARecoveryPickWaitsForTheOpenReleaseAnswer) {
  cells = 2;
  answer({1.0, 0.0, 1.0}); // Round 1 holds; round 2's prepared pick is empty; its recovery holds.
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal);
  for (int i = 0; i < 2000 && TaskManagerTestAccess::grasp(*manager) != GraspState::Empty; ++i) {
    pump();
  }
  ASSERT_EQ(TaskManagerTestAccess::grasp(*manager), GraspState::Empty);
  ASSERT_TRUE(delayed_release_header && delayed_release_response);
  for (int i = 0; i < 100; ++i) pump();
  EXPECT_EQ(std::count(goals.begin(), goals.end(), "recover"), 0);
  EXPECT_EQ(TaskManagerTestAccess::detail(*manager), "Checking the grasp");
  EXPECT_EQ(result.wait_for(0s), std::future_status::timeout);
  release_service->send_response(*delayed_release_header, *delayed_release_response);
  wait(result);
  EXPECT_TRUE(result.get().result->success) << result.get().result->message;
  EXPECT_EQ(std::count(goals.begin(), goals.end(), "recover"), 1);
}

// Phase 4c: the tick that ends a retry wait only ends it; the stage starts on the next tick.
class DemoProgressTest : public DemoFeedbackTest {};

TEST_F(DemoProgressTest, TheTickThatEndsARetryWaitDoesNotStartTheStage) {
  approach->failures = 1;
  auto goal = send(); ASSERT_TRUE(goal);
  ASSERT_TRUE(reach_detail("Retry 1: test failure"));
  ASSERT_EQ(approach->runs, 1);
  std::this_thread::sleep_for(900ms); // Past demo.retry_delay (0.8 s); no pump, so no timer tick.
  TaskManagerTestAccess::tick_demo(*manager);
  EXPECT_EQ(approach->runs, 1);
  TaskManagerTestAccess::tick_demo(*manager);
  EXPECT_EQ(approach->runs, 2);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success) << result.get().result->message;
}

// Standalone menu 5 beside a running right return: the left return is deferred.
class DemoBoundaryDeferredTest : public DemoBoundaryTest {
protected:
  void SetUp() override {
    DemoBoundaryTest::SetUp();
    side.left_supported = side.stall = true;
    TaskManagerTestAccess::start_right_return(*manager, "left_return");
    auto running = send_refine(); ASSERT_TRUE(running);
    auto result = refine_client->async_get_result(running); wait(result);
    ASSERT_TRUE(result.get().result->success);
    ASSERT_EQ(side.left_starts, 0);
  }
  bool accepts(const std::string & name, const std::string & arm) {
    auto cup = rclcpp_action::create_client<action::ApproachCup>(node, name);
    EXPECT_TRUE(cup->wait_for_action_server(2s));
    action::ApproachCup::Goal request;
    request.arm = arm;
    request.cup_id = "cup";
    request.execute = true;
    auto accepted = cup->async_send_goal(request); wait(accepted);
    return accepted.get() != nullptr;
  }
};

TEST_F(DemoBoundaryDeferredTest, LeftAndTwoArmCupActionsWaitForTheDeferredLeftReturn) {
  EXPECT_FALSE(accepts("/approach_cup", "left"));
  EXPECT_FALSE(accepts("/handover_cup", "left"));
  // The right return has arrived; no tick has started the left one yet.
  TaskManagerTestAccess::stop_timer(*manager);
  side.state.state = ExecutionState::Succeeded;
  EXPECT_FALSE(accepts("/approach_cup", "left"));
  EXPECT_FALSE(accepts("/handover_cup", "left"));
  EXPECT_EQ(side.left_starts, 0);
  EXPECT_EQ(approach->runs + handover_cup->runs, 0);
  TaskManagerTestAccess::tick(*manager); // The left return starts, and has arrived a tick later.
  EXPECT_EQ(side.left_starts, 1);
  TaskManagerTestAccess::tick(*manager);
  EXPECT_TRUE(accepts("/approach_cup", "left"));
}

// Phase 6: a fault in each wait between stages ends the demo; what the wait was for never starts.
TEST_F(DemoProgressTest, AFaultInARetryWaitStartsNoRetry) {
  approach->failures = 1;
  auto goal = send(); ASSERT_TRUE(goal);
  ASSERT_TRUE(reach_detail("Retry 1: test failure"));
  expect_fault_ends(goal, 1000ms); // Past demo.retry_delay (0.8 s).
  EXPECT_EQ(approach->runs, 1);
}

TEST_F(DemoProgressTest, AFaultAtThePlaceGateStartsNoNextCycle) {
  side.left_supported = true;
  pour->may_finish = [this] {
    cell_picks = 0;
    side.stall_left = true; // The place_left_return after this pour stays unsent.
    return true;
  };
  auto goal = send("loop"); ASSERT_TRUE(goal);
  ASSERT_TRUE(reach_detail("Waiting for place_left_return to be sent before PICK_DYNAMIXEL"));
  side.state.motion_sent = true; // Opens the gate on the next tick without the fault.
  expect_fault_ends(goal);
  EXPECT_GE(side.cancels, 1);
}

class DemoProgressCupRecoveryTest : public DemoCupRecoveryTest {
protected:
  void new_cup() {
    geometry_msgs::msg::Point cup;
    cup.x = .45;
    cup_at = cup;
  }
};

TEST_F(DemoProgressCupRecoveryTest, AFaultWhileANewCupIsAwaitedStartsNoViaMove) {
  auto goal = send(); ASSERT_TRUE(goal);
  ASSERT_TRUE(cup_waiting());
  new_cup(); // Seen from the next pump on.
  expect_fault_ends(goal);
  EXPECT_EQ(side.order, (std::vector<std::string>{"right_return", "left_return"}));
}

TEST_F(DemoProgressCupRecoveryTest, AFaultDuringTheViaMoveStopsItAndStartsNoApproach) {
  auto goal = send(); ASSERT_TRUE(goal);
  ASSERT_TRUE(cup_waiting());
  side.stall_left = true;
  new_cup();
  for (int i = 0; i < 1000 && side.order.size() < 3; ++i) pump();
  ASSERT_EQ(side.order.size(), 3u);
  ASSERT_EQ(side.order[2], kCupRecoverVia);
  expect_fault_ends(goal);
  EXPECT_GE(side.cancels, 1);
  EXPECT_EQ(approach->runs, 1);
}

// Phase 6: an empty hand or a side failure together with something that wins over it.
class DemoProgressOverlapTest : public DemoGraspRecoverTest {
protected:
  bool measured = false;
  // The grasp check of pick number `empty` stays open until `measured`, then finds nothing.
  void open_check_at(int empty) {
    service = node->create_service<Check>("/ffw_grasp/right_wrist/check_grasp",
        [this, empty](Check::Request::ConstSharedPtr, Check::Response::SharedPtr response) {
          response->measured = picks < empty || measured;
          response->near = picks < empty ? 1.0 : 0.0;
          response->valid = 1.0;
        });
  }
  bool checking(int pick) {
    for (int i = 0; i < 1000; ++i) {
      if (picks == pick && TaskManagerTestAccess::detail(*manager) == "Checking the grasp") return true;
      pump();
    }
    return false;
  }
};

TEST_F(DemoProgressOverlapTest, ACancelWinsOverAnEmptyHand) {
  cells = 9;
  open_check_at(1);
  auto goal = send(); ASSERT_TRUE(goal);
  ASSERT_TRUE(checking(1));
  auto cancel = client->async_cancel_goal(goal);
  measured = true;
  wait(cancel);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().result->error_code, "CANCELLED");
  EXPECT_FALSE(result.get().result->can_resume);
  EXPECT_EQ(goals, (std::vector<std::string>{"pick"})); // Not picked again.
}

TEST_F(DemoProgressOverlapTest, ASideFailureWinsOverAnEmptyHand) {
  cells = 9;
  side.left_supported = true;
  side.stall_left = true; // The left return of round 1 runs beside the pick of round 2.
  open_check_at(2);
  auto goal = send(); ASSERT_TRUE(goal);
  ASSERT_TRUE(checking(2));
  ASSERT_EQ(side.active, "left");
  side.fail(false);
  measured = true;
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().result->error_code, "SIDE_ARM_FAILED");
  EXPECT_FALSE(result.get().result->can_resume);
  EXPECT_EQ(goals, (std::vector<std::string>{"pick", "pick"})); // Not picked again.
}

TEST_F(DemoProgressOverlapTest, ACancelWinsOverASideFailure) {
  side.stall = true;
  side.ignore_cancel = true;
  refine->stall = true;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 1000 && refine->runs == 0; ++i) pump();
  ASSERT_EQ(refine->runs, 1);
  manager->request_shutdown(); // Cancels at once: the side fails before the next tick.
  side.fail(false);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(TaskManagerTestAccess::side_failed(*manager)); // Seen, not reported.
  EXPECT_EQ(result.get().result->error_code, "CANCELLED");
  EXPECT_FALSE(result.get().result->can_resume);
}

TEST_F(DemoProgressTest, ASideFailureBeforeMotionRetriesARunningApproach) {
  side.stall = true;
  approach->stall = true;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 1000 && approach->runs == 0; ++i) pump();
  ASSERT_EQ(approach->runs, 1);
  side.fail(true); // The right return was accepted but failed before it moved.
  EXPECT_TRUE(reach_detail(
      "Retry 1: right arm return EXECUTION_FAILED: test side failure"));
  approach->stall = side.stall = false;
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_TRUE(result.get().result->success) << result.get().result->message;
  EXPECT_EQ(approach->runs, 2);
}

TEST_F(DemoProgressCupRecoveryTest, AMovedCupWithoutASidePortWaitsForTheOperator) {
  TaskManagerTestAccess::remove_side(*manager);
  auto goal = send(); ASSERT_TRUE(goal);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().result->error_code, "CUP_MOVED");
  EXPECT_TRUE(result.get().result->can_resume);
  EXPECT_EQ(refine->runs, 1);
}

// Each way back from REFINE_CUP or PLACE_CUP cancels the pick prepared beside it, once.
class DemoProgressPreparedPickTest : public DemoPrepareTest {
protected:
  void expect_prepared_cancelled(const std::string & detail, std::size_t request) {
    ASSERT_TRUE(reach_detail(detail)) << TaskManagerTestAccess::detail(*manager);
    ASSERT_GT(observed_requests.size(), request);
    ASSERT_TRUE(observed_requests[request] && observed_requests[request]->hold_requested);
    EXPECT_TRUE(observed_requests[request]->cancel_wanted);
    EXPECT_FALSE(observed_requests[request]->owned);
  }
};

TEST_F(DemoProgressPreparedPickTest, ARefineRetryCancelsIt) {
  cells = 2;
  refine->failures = 1;
  refine->failure = "RIM_NOT_CONFIRMED";
  auto goal = send(); ASSERT_TRUE(goal);
  expect_prepared_cancelled("Retry 1: test failure", 1);
}

TEST_F(DemoProgressPreparedPickTest, ACupRecoveryCancelsIt) {
  cells = 2;
  side.left_supported = true;
  side.stall_left = true;
  refine->failures = 1;
  refine->failure = "CUP_MOVED";
  auto goal = send(); ASSERT_TRUE(goal);
  expect_prepared_cancelled(
      "CUP_RECOVERY 1/2: left arm to the initial pose holding the cell", 1);
}

TEST_F(DemoProgressPreparedPickTest, ThePlaceGatesWayToReturnInitialCancelsIt) {
  cells = 1;
  side.left_supported = true;
  pour->may_finish = [this] {
    cell_picks = 0;
    side.stall_left = true; // The place_left_return after this pour stays unsent.
    return true;
  };
  auto goal = send("loop"); ASSERT_TRUE(goal);
  ASSERT_TRUE(reach_detail("Waiting for place_left_return to be sent before PICK_DYNAMIXEL"));
  ASSERT_EQ(observed_requests.size(), 3u); // Round 1, the empty check, PLACE_CUP's prepared pick.
  EXPECT_FALSE(observed_requests[2]->cancel_wanted);
  side.fail(true);
  for (int i = 0; i < 500 && TaskManagerTestAccess::stage(*manager) != "RETURN_INITIAL"; ++i) pump();
  ASSERT_EQ(TaskManagerTestAccess::stage(*manager), "RETURN_INITIAL");
  EXPECT_TRUE(observed_requests[2]->cancel_wanted);
  EXPECT_FALSE(observed_requests[2]->owned);
}

// The right return may still arrive after the cancel; the left one queued behind it must not follow.
TEST_F(DemoProgressTest, AnOperatorCancelDropsTheDeferredLeftReturn) {
  side.left_supported = side.stall = side.ignore_cancel = true;
  stall_pick_at = 2;
  auto goal = send(); ASSERT_TRUE(goal);
  for (int i = 0; i < 1000 && refine->runs == 0; ++i) pump();
  ASSERT_EQ(refine->runs, 1);
  for (int i = 0; i < 50; ++i) pump();
  ASSERT_EQ(side.left_starts, 0); // Deferred behind the right return.
  auto cancel = client->async_cancel_goal(goal); wait(cancel);
  auto result = client->async_get_result(goal); wait(result);
  EXPECT_EQ(result.get().result->error_code, "CANCELLED");
  side.stall = false; // The right arm arrives after the demo has ended.
  for (int i = 0; i < 100; ++i) pump();
  EXPECT_EQ(side.state.state, ExecutionState::Succeeded);
  EXPECT_EQ(side.left_starts, 0);
}

TEST_F(DemoProgressTest, ARefusedPlaceLeftReturnSkipsThePlaceGate) {
  side.left_supported = true;
  side.refuse_only = "place_left_return";
  pour->may_finish = [this] { cell_picks = 0; return true; };
  ::testing::internal::CaptureStderr();
  auto goal = send("loop");
  for (int i = 0; goal && i < 1500 && TaskManagerTestAccess::stage(*manager) != "RETURN_INITIAL"; ++i) pump();
  const auto log = ::testing::internal::GetCapturedStderr();
  ASSERT_TRUE(goal);
  EXPECT_EQ(TaskManagerTestAccess::stage(*manager), "RETURN_INITIAL");
  EXPECT_NE(log.find("Left arm return place_left_return skipped"), std::string::npos) << log;
  EXPECT_EQ(log.find("Loop: "), std::string::npos) << log; // The gate's own way out.
}
} // namespace
} // namespace demo_1f
