#include "demo_1f/runtime/state/robot_context.hpp"

namespace demo_1f {
RobotContext::RobotContext(rclcpp::Node & node, const Config & config, HeadCupTrackConfig head_tracking)
    : node_(node), config_(config), head_cup_tracker_(head_tracking),
      buffer_(node.get_clock()), listener_(buffer_, &node, config.tf_spin_thread) {
  for (const auto & [side, arm] : config_.arms) {
    (void)side;
    gripper_history_.try_emplace(arm.gripper_joint);
  }
  cup_subscription_ = node.create_subscription<msg::CupObservation>(
      "/perception/cup", rclcpp::QoS(5), [this](msg::CupObservation::ConstSharedPtr message) {
        RCLCPP_INFO_ONCE(node_.get_logger(),
            "Cup input received: topic=%s id=%s source=%s frame=%s",
            cup_subscription_->get_topic_name(),
            message->cup_id.c_str(),
            message->source.c_str(),
            message->header.frame_id.c_str());
        queue_cup(message);
      });
  wrist_subscription_ = node.create_subscription<msg::CupObservation>(
      "/perception/wrist_cup", rclcpp::QoS(5), [this](msg::CupObservation::ConstSharedPtr message) {
        if (((message->source == "wrist_left" || message->source == "wrist_right") &&
                message->observation_type == 2) ||
            (message->source == "wrist_left_init" &&
                message->observation_type == msg::CupObservation::BODY)) {
          queue_cup(message);
        }
      });
  // Release-time rim check (wrist_cup_check.py): found rim center at the saved rim height.
  wrist_check_subscription_ = node.create_subscription<msg::CupObservation>(
      "/perception/wrist_cup_check", rclcpp::QoS(5),
      [this](msg::CupObservation::ConstSharedPtr message) {
        if (message->source == "wrist_left_check" &&
            message->observation_type == msg::CupObservation::BODY) {
          queue_cup(message);
        }
      });
  basket_subscription_ = node.create_subscription<geometry_msgs::msg::PoseStamped>(
      "/demo/basket_pose", rclcpp::QoS(1).transient_local(),
      [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
        observe_basket(*message);
      });
  view_request_ = node.create_publisher<std_msgs::msg::Header>("/wrist_cup_init/view_request",
      rclcpp::QoS(1).reliable());
  cup_tf_timer_ = node.create_wall_timer(std::chrono::milliseconds(10), [this]() {
    process_pending_cups();
  });
  // Measurement only: latest TCP TF age as this node sees it, logged every 5 s.
  tf_age_timer_ = node.create_wall_timer(std::chrono::milliseconds(100), [this]() {
    sample_tf_age();
  });
  subscription_ = node.create_subscription<sensor_msgs::msg::JointState>(config.joint_states_topic,
      rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::JointState::ConstSharedPtr message) {
        observe_joints(*message);
      });
}

void RobotContext::observe_basket(const geometry_msgs::msg::PoseStamped & pose) {
  std::lock_guard<std::mutex> lock(mutex_);
  basket_ = pose;
}

std::optional<geometry_msgs::msg::PoseStamped> RobotContext::basket() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return basket_;
}

void RobotContext::request_wrist_view(bool on) {
  std_msgs::msg::Header request;
  request.stamp = node_.now();
  request.frame_id = on ? "view" : ""; // wrist_cup_init: "view" opens its window, "" closes it.
  view_request_->publish(request);
}

Snapshot RobotContext::snapshot() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

void RobotContext::set_task(const std::string & state,
    const std::string & direction,
    const std::string & code,
    const std::string & detail) {
  std::lock_guard<std::mutex> lock(mutex_);
  state_.task_state = state;
  state_.direction = direction;
  state_.error_code = code;
  state_.detail = detail;
}

void RobotContext::set_phase(const std::string & phase, const std::string & completed) {
  std::lock_guard<std::mutex> lock(mutex_);
  state_.phase = phase;
  state_.last_completed_step = completed;
  steps_.observe(phase, completed);
}

void RobotContext::begin_steps(StepProgress steps) {
  std::lock_guard<std::mutex> lock(mutex_);
  steps_ = std::move(steps);
}

void RobotContext::skip_step(const std::string & name) {
  std::lock_guard<std::mutex> lock(mutex_);
  steps_.skip(name);
}

std::vector<StepProgress::Step> RobotContext::steps() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return steps_.steps();
}

void RobotContext::set_execution(const ExecutionResult & result) {
  std::lock_guard<std::mutex> lock(mutex_);
  state_.execution = result;
}

} // namespace demo_1f
