#pragma once
#include "demo_1f/motions/common/cup_config.hpp"
#include "demo_1f/runtime/state/robot_context.hpp"
#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>

namespace demo_1f {
std::optional<geometry_msgs::msg::Pose> approach_tcp_target(const geometry_msgs::msg::Pose & body,
    const ApproachConfig & config,
    const std::string & arm,
    double uncertainty,
    std::string & reason);
// Fixed MOVE_TO_OBSERVE hand orientation: tcp_yaw_deg (mirrored right) and tcp_pitch_deg down.
geometry_msgs::msg::Quaternion approach_fixed_orientation(
    const ApproachConfig & config, const std::string & arm);
// Cup view TCP pose: cup_view_back behind the rim along tcp_yaw_deg (mirrored right),
// cup_view_up above it, hand pitched cup_view_pitch_deg down. body Z is the cup middle.
geometry_msgs::msg::Pose cup_view_pose(const geometry_msgs::msg::Pose & body,
    const ApproachConfig & config, const std::string & arm);
geometry_msgs::msg::Pose tilt_tcp_target(
    const geometry_msgs::msg::Pose & pose, double degrees, double ceiling_degrees);
moveit_msgs::msg::PlanningScene make_approach_scene(const Config & robot,
    const ApproachConfig & config,
    const geometry_msgs::msg::Pose & body,
    double uncertainty);

// Detach and delete a held demo cup; a cup standing in the world is left alone.
moveit_msgs::msg::PlanningScene make_cup_release_scene(const Config & robot);

// Cup handover scene swap: detach from the giver (MoveIt returns it to the world), then attach
// to the receiver. The giver's fingers may still touch the cup until it lets go.
// Before the receiver closes on a cup still held by the giver: allow receiver hand contact.
// allowed=false checks those pairs again (continuous handover falling back before motion).
moveit_msgs::msg::PlanningScene make_cup_contact_scene(
    const Config & robot, const std::string & receiver, bool allowed = true);
moveit_msgs::msg::PlanningScene make_cup_detach_scene(
    const Config & robot, const std::string & giver);
moveit_msgs::msg::PlanningScene make_cup_attach_scene(
    const Config & robot, const std::string & receiver, const std::string & giver);
// Place: the open hand leaves the cup in the world; its fingers and palm may still touch it.
moveit_msgs::msg::PlanningScene make_cup_place_scene(const Config & robot, const std::string & arm);

class ApproachScenePort {
public:
  virtual ~ApproachScenePort() = default;
  virtual bool ready() const = 0;
  virtual bool apply(const moveit_msgs::msg::PlanningScene & scene) = 0;
  virtual ExecutionResult poll() = 0;
};

class ApproachScene final : public ApproachScenePort {
public:
  // A late answer still settles the update: warn at kSlowWarn, fault only at kGiveUp.
  static constexpr double kSlowLog = 1.0;
  static constexpr double kSlowWarn = 5.0;
  static constexpr double kGiveUp = 30.0;

  explicit ApproachScene(rclcpp::Node & node);
  bool ready() const override;
  bool apply(const moveit_msgs::msg::PlanningScene & scene) override;
  ExecutionResult poll() override;

private:
  bool waited_too_long();
  void log_duration() const;

  rclcpp::Logger logger_;
  rclcpp::Client<moveit_msgs::srv::ApplyPlanningScene>::SharedPtr client_;
  rclcpp::Client<moveit_msgs::srv::ApplyPlanningScene>::SharedFuture future_;
  rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr query_client_;
  rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedFuture query_;
  moveit_msgs::msg::PlanningScene pending_scene_;
  TimePoint started_;
  TimePoint queried_;
  bool slow_warned_{false};
  bool timed_out_{false};
};

} // namespace demo_1f
