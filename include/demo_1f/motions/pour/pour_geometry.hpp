#pragma once
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <optional>
#include "demo_1f/runtime/speeds.hpp"
#include <string>
#include <vector>

namespace demo_1f {
// Pour over the measured basket, from the right-hand transfer hold (demo.yaml pour.*).
struct PourConfig {
  double angle_deg{130};        // Tilt commanded.
  // Smaller tilts tried in order when a tilt fails to plan before moving (wrist joint limits).
  std::vector<double> fallback_angles_deg{115, 100};
  double hand_yaw_deg{-90};     // Hand turn about the upright cup axis before the pour.
  double direction_deg{90};     // Lip direction in base_link; 90 = +y = right to left.
  double approach_margin{.03};  // Upright cup bottom above the wall top while moving over.
  double wall_height{.08};      // Basket wall top above the measured basket pose.
  double lip_radius{.043};      // Real cup radius at the rim.
  double axis_behind_tcp{.04};  // Cup axis behind the TCP along the hand heading.
  double grasp_height{.12};     // TCP above the cup bottom.
  double hold_tolerance{.02};   // TCP distance from the transfer hold pose allowed at start.
  double inner_length{.295}, inner_width{.21}; // Basket inside at the rim (ffw_grasp task).
  double inner_margin{.03};     // Lip target kept this far inside the rim, any basket yaw.
  // Sweep: tilt to the start angle, then follow the lip targets while tilting to angle_deg.
  double sweep_start_angle_deg{100};
  double sweep_high_angle_deg{85}; // Fast tilt up high, below the angle that spills.
  double sweep_start_shift{0};     // Start lip target along the direction from the basket center.
  double sweep_end_shift{-.12};    // End lip target; angle_deg and fallbacks are end angles.
  double sweep_hold{1.0};          // Pause at the end before the lift and return.
  double sweep_lift{.06};          // Least TCP rise while standing the cup up at the end.
  double sweep_clearance{.115};    // Lip above the wall top during the sweep.
  // Continuous return: tilted rise up and inward, then one joint line to the pre-pour joints.
  bool sweep_continuous_return{false}; // After the hold: pour_rise + pour_return_line in one path.
  double sweep_rise{.06};              // Rise height h.
  double sweep_rise_untilt{.5};        // Share of the untilt done during the rise (0 keeps the tilt).
  double sweep_rise_inward{.03};       // Horizontal move d toward the start target.
  double sweep_rise_line_tolerance{.005}; // Step::tcp_line_tolerance of the rise.
  // Loaded from speeds.yaml.
  double ptp_speed{}, ptp_acceleration{}; // pour_above
  MotionScale return_scale;
  double tilt_speed{}, tilt_acceleration{};
  double sweep_speed{}, sweep_acceleration{};
  double sweep_tilt_speed{}, sweep_tilt_acceleration{}; // pour_tilt and PTP pour_lift_mid.
  std::string validate() const;
};

PourConfig load_pour_config(rclcpp::Node & node, const SpeedConfig & speeds);

struct PourSweepPlan {
  geometry_msgs::msg::Pose above, lowered, tilted; // Start TCP: raised, upright, at the start angle.
  geometry_msgs::msg::Pose high; // At sweep_high_angle_deg, lip straight above the start target by raise.
  std::vector<double> end_angles;                  // angle_deg, then fallback_angles_deg.
  std::vector<geometry_msgs::msg::Pose> ends;      // End TCP at each end angle.
  std::vector<geometry_msgs::msg::Pose> sweep_mids; // TCP at the middle lip target for each end angle.
  std::vector<geometry_msgs::msg::Pose> lifts;     // End TCP raised by max(lift, raise), upright.
  std::vector<geometry_msgs::msg::Pose> lift_mids; // Halfway up, half untilted (shorter IK hops).
  std::vector<geometry_msgs::msg::Pose> uprights;  // End TCP position, upright hand.
  std::vector<geometry_msgs::msg::Pose> rises;     // End TCP up by sweep_rise, inward, partly untilted.
  std::vector<double> end_raises;                  // Upright cup bottom raise at each end TCP.
  geometry_msgs::msg::Point start_lip, mid_lip, end_lip;
  geometry_msgs::msg::Vector3 lip_in_tcp;          // Lip in the TCP frame (any tilt).
  double raise{0};                                 // At the start TCP.
  bool start_clamped{false}, end_clamped{false};
};

// TCP poses for a cup held upright at tcp; basket is the measured outer bottom center with
// x along its long side (wrist_basket_init).
std::optional<PourSweepPlan> plan_pour_sweep(const geometry_msgs::msg::Pose & tcp,
    const geometry_msgs::msg::Pose & basket,
    double cup_height,
    const PourConfig & config,
    std::string & reason);
} // namespace demo_1f
