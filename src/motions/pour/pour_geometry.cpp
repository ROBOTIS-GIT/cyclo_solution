#include "demo_1f/motions/pour/pour_geometry.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace demo_1f {
std::string PourConfig::validate() const {
  for (double v : {angle_deg, hand_yaw_deg, direction_deg,
           approach_margin, wall_height, lip_radius, axis_behind_tcp, grasp_height,
           ptp_speed, tilt_speed, tilt_acceleration,
           hold_tolerance, inner_length, inner_width,
           inner_margin, sweep_start_angle_deg, sweep_high_angle_deg, sweep_start_shift,
           sweep_end_shift,
           sweep_speed, sweep_acceleration, sweep_hold, sweep_lift, sweep_clearance,
           sweep_tilt_speed, sweep_tilt_acceleration, sweep_rise, sweep_rise_inward,
           sweep_rise_line_tolerance, sweep_rise_untilt}) {
    if (!std::isfinite(v)) return "Pour settings must be finite";
  }
  if (sweep_start_angle_deg < 10 || sweep_start_angle_deg > angle_deg || angle_deg > 170) {
    return "Sweep start angle must be 10..angle_deg, angle_deg up to 170 deg";
  }
  if (sweep_high_angle_deg < 10 || sweep_high_angle_deg > sweep_start_angle_deg) {
    return "Sweep high angle must be 10..sweep_start_angle_deg";
  }
  double previous = angle_deg;
  for (double a : fallback_angles_deg) {
    if (!std::isfinite(a) || a < 90 || a >= previous) {
      return "Fallback pour angles must decrease from angle_deg and stay at 90 deg or more";
    }
    if (a < sweep_start_angle_deg) {
      return "Fallback pour angles must stay at sweep_start_angle_deg or more";
    }
    previous = a;
  }
  if (std::abs(sweep_start_shift) > .15 || std::abs(sweep_end_shift) > .15 || sweep_speed <= 0 ||
      sweep_speed > 1 || sweep_acceleration <= 0 || sweep_acceleration > 1 || sweep_hold < 0 ||
      sweep_hold > 30 || sweep_lift < 0 || sweep_lift > .2 || sweep_clearance < 0 ||
      sweep_clearance > .2 || sweep_tilt_speed <= 0 || sweep_tilt_speed > 1 ||
      sweep_tilt_acceleration <= 0 || sweep_tilt_acceleration > 1) {
    return "Invalid pour sweep shift, speed, hold, lift or clearance";
  }
  if (sweep_rise < 0 || sweep_rise > .2 || sweep_rise_inward < 0 || sweep_rise_inward > .15 ||
      sweep_rise_line_tolerance <= 0 || sweep_rise_line_tolerance > .05 ||
      sweep_rise_untilt < 0 || sweep_rise_untilt > 1) {
    return "Invalid pour sweep rise, inward move, untilt or line tolerance";
  }
  if (std::abs(hand_yaw_deg) > 180 ||
      approach_margin < 0 || wall_height <= 0 || lip_radius <= 0 || axis_behind_tcp < 0 ||
      grasp_height <= 0 ||
      ptp_speed <= 0 || ptp_speed > .5 * kMenuCapOverride ||
      return_scale.velocity > .5 * kMenuCapOverride || hold_tolerance <= 0 ||
      tilt_speed <= 0 || tilt_speed > 1 || tilt_acceleration <= 0 || tilt_acceleration > 1 ||
      inner_margin < 0 || inner_length <= 2 * inner_margin || inner_width <= 2 * inner_margin) {
    return "Invalid pour geometry, timing or speed";
  }
  return {};
}

PourConfig load_pour_config(rclcpp::Node & node, const SpeedConfig & speeds) {
  PourConfig c;
  rcl_interfaces::msg::ParameterDescriptor d;
  d.read_only = true;
  auto number = [&](const char * name, double & value) {
    value = node.declare_parameter(std::string("pour.") + name, value, d);
  };
  number("angle_deg", c.angle_deg);
  c.fallback_angles_deg =
      node.declare_parameter("pour.fallback_angles_deg", c.fallback_angles_deg, d);
  number("hand_yaw_deg", c.hand_yaw_deg);
  number("direction_deg", c.direction_deg);
  number("approach_margin", c.approach_margin);
  number("wall_height", c.wall_height);
  number("lip_radius", c.lip_radius);
  number("axis_behind_tcp", c.axis_behind_tcp);
  number("grasp_height", c.grasp_height);
  number("hold_tolerance", c.hold_tolerance);
  number("inner_length", c.inner_length);
  number("inner_width", c.inner_width);
  number("inner_margin", c.inner_margin);
  number("sweep_start_angle_deg", c.sweep_start_angle_deg);
  number("sweep_high_angle_deg", c.sweep_high_angle_deg);
  number("sweep_start_shift", c.sweep_start_shift);
  number("sweep_end_shift", c.sweep_end_shift);
  number("sweep_hold", c.sweep_hold);
  number("sweep_lift", c.sweep_lift);
  number("sweep_clearance", c.sweep_clearance);
  c.sweep_continuous_return =
      node.declare_parameter("pour.sweep_continuous_return", c.sweep_continuous_return, d);
  number("sweep_rise", c.sweep_rise);
  number("sweep_rise_inward", c.sweep_rise_inward);
  number("sweep_rise_line_tolerance", c.sweep_rise_line_tolerance);
  number("sweep_rise_untilt", c.sweep_rise_untilt);
  const auto above = speeds.resolve("pour.above");
  c.ptp_speed = above.velocity;
  c.ptp_acceleration = above.acceleration;
  const auto tilt = speeds.resolve("pour.tilt_lift_lin");
  c.tilt_speed = tilt.velocity;
  c.tilt_acceleration = tilt.acceleration;
  const auto sweep = speeds.resolve("pour.sweep_lin");
  c.sweep_speed = sweep.velocity;
  c.sweep_acceleration = sweep.acceleration;
  const auto sweep_turn = speeds.resolve("pour.sweep_tilt_lift_mid");
  c.sweep_tilt_speed = sweep_turn.velocity;
  c.sweep_tilt_acceleration = sweep_turn.acceleration;
  c.return_scale = speeds.resolve("pour.return");
  const auto reason = c.validate();
  if (!reason.empty()) throw std::invalid_argument(reason);
  return c;
}

namespace {
geometry_msgs::msg::Pose to_pose(const tf2::Vector3 & p, const tf2::Quaternion & q) {
  geometry_msgs::msg::Pose pose;
  pose.position.x = p.x();
  pose.position.y = p.y();
  pose.position.z = p.z();
  pose.orientation = tf2::toMsg(q.normalized());
  return pose;
}

// Shared pour geometry: the turned upright hand, its lip and the basket rim box.
struct PourBase {
  tf2::Vector3 t0, turned, rim, lip, tilt_axis, d, long_axis, short_axis;
  tf2::Vector3 center;
  tf2::Quaternion hand;
  double top{0}, half_l{0}, half_w{0}, cup_height{0};

  // Shifted lip target kept inside the rim in the basket frame (any basket yaw).
  tf2::Vector3 goal(double shift, double clearance, bool & clamped) const {
    const tf2::Vector3 offset = d * shift;
    const double along = offset.dot(long_axis), across = offset.dot(short_axis);
    const double kept_along = std::clamp(along, -half_l, half_l);
    const double kept_across = std::clamp(across, -half_w, half_w);
    const tf2::Vector3 kept = long_axis * kept_along + short_axis * kept_across;
    clamped = kept_along != along || kept_across != across;
    return tf2::Vector3(center.x() + kept.x(), center.y() + kept.y(), top + clearance);
  }

  tf2::Quaternion tilt(double angle_deg) const {
    return tf2::Quaternion(tilt_axis, angle_deg * M_PI / 180);
  }

  // TCP with the lip on goal at this tilt.
  tf2::Vector3 tcp_for(const tf2::Vector3 & goal, double angle_deg) const {
    return goal - tf2::quatRotate(tilt(angle_deg), lip - turned);
  }

  // Upright cup bottom raise needed at TCP pour.
  double raise_at(const tf2::Vector3 & pour, double approach_margin) const {
    const double bottom = rim.z() - cup_height + (pour.z() - t0.z());
    return std::max(0.0, top + approach_margin - bottom);
  }
};

std::optional<PourBase> pour_base(const geometry_msgs::msg::Pose & tcp,
    const geometry_msgs::msg::Pose & basket_pose,
    double cup_height,
    const PourConfig & c,
    std::string & reason) {
  reason = c.validate();
  if (!reason.empty()) return std::nullopt;
  tf2::Quaternion q0;
  tf2::fromMsg(tcp.orientation, q0);
  if (q0.length2() < .5) {
    reason = "Invalid TCP orientation";
    return std::nullopt;
  }
  q0.normalize();
  PourBase b;
  b.cup_height = cup_height;
  b.t0 = tf2::Vector3(tcp.position.x, tcp.position.y, tcp.position.z);
  // SG2 forward is TCP -Z; the transfer hold keeps it level.
  tf2::Vector3 heading = tf2::quatRotate(q0, tf2::Vector3(0, 0, -1));
  heading.setZ(0);
  if (heading.length() < .9) {
    reason = "TCP heading is not level; the cup is not held upright";
    return std::nullopt;
  }
  heading.normalize();
  const tf2::Vector3 axis = b.t0 - heading * c.axis_behind_tcp; // Cup axis at TCP height.
  // Turn hand and cup about the upright cup axis; the cup stays upright.
  const tf2::Quaternion yaw(tf2::Vector3(0, 0, 1), c.hand_yaw_deg * M_PI / 180);
  b.turned = axis + tf2::quatRotate(yaw, b.t0 - axis);
  b.hand = (yaw * q0).normalized();
  const double direction = c.direction_deg * M_PI / 180;
  b.d = tf2::Vector3(std::cos(direction), std::sin(direction), 0);
  b.tilt_axis = tf2::Vector3(-b.d.y(), b.d.x(), 0); // z x d: the top falls toward d.
  b.rim = tf2::Vector3(axis.x(), axis.y(), b.t0.z() + cup_height - c.grasp_height);
  b.lip = b.rim + b.d * c.lip_radius;
  const auto & basket = basket_pose.position;
  b.center = tf2::Vector3(basket.x, basket.y, basket.z);
  b.top = basket.z + c.wall_height;
  tf2::Quaternion basket_q;
  tf2::fromMsg(basket_pose.orientation, basket_q);
  tf2::Vector3 long_axis = basket_q.length2() > .5 ? tf2::quatRotate(basket_q.normalized(),
                                                        tf2::Vector3(1, 0, 0)) :
                                                    tf2::Vector3(1, 0, 0);
  long_axis.setZ(0);
  b.long_axis = long_axis.length() > .5 ? long_axis.normalized() : tf2::Vector3(1, 0, 0);
  b.short_axis = tf2::Vector3(-b.long_axis.y(), b.long_axis.x(), 0);
  b.half_l = c.inner_length / 2 - c.inner_margin;
  b.half_w = c.inner_width / 2 - c.inner_margin;
  return b;
}

geometry_msgs::msg::Point to_point(const tf2::Vector3 & p) {
  geometry_msgs::msg::Point point;
  point.x = p.x();
  point.y = p.y();
  point.z = p.z();
  return point;
}
} // namespace

std::optional<PourSweepPlan> plan_pour_sweep(const geometry_msgs::msg::Pose & tcp,
    const geometry_msgs::msg::Pose & basket_pose,
    double cup_height,
    const PourConfig & c,
    std::string & reason) {
  const auto b = pour_base(tcp, basket_pose, cup_height, c, reason);
  if (!b) return std::nullopt;
  PourSweepPlan plan;
  const tf2::Vector3 start_goal =
      b->goal(c.sweep_start_shift, c.sweep_clearance, plan.start_clamped);
  const tf2::Vector3 end_goal = b->goal(c.sweep_end_shift, c.sweep_clearance, plan.end_clamped);
  const tf2::Vector3 mid_goal = start_goal.lerp(end_goal, .5);
  plan.start_lip = to_point(start_goal);
  plan.mid_lip = to_point(mid_goal);
  plan.end_lip = to_point(end_goal);
  const tf2::Vector3 lip_local = tf2::quatRotate(b->hand.inverse(), b->lip - b->turned);
  plan.lip_in_tcp.x = lip_local.x();
  plan.lip_in_tcp.y = lip_local.y();
  plan.lip_in_tcp.z = lip_local.z();
  const tf2::Vector3 start = b->tcp_for(start_goal, c.sweep_start_angle_deg);
  plan.raise = b->raise_at(start, c.approach_margin);
  plan.lowered = to_pose(start, b->hand);
  plan.above = to_pose(start + tf2::Vector3(0, 0, plan.raise), b->hand);
  plan.tilted = to_pose(start, b->tilt(c.sweep_start_angle_deg) * b->hand);
  const tf2::Vector3 high_goal = start_goal + tf2::Vector3(0, 0, plan.raise);
  plan.high = to_pose(b->tcp_for(high_goal, c.sweep_high_angle_deg),
      b->tilt(c.sweep_high_angle_deg) * b->hand);
  plan.end_angles.push_back(c.angle_deg);
  plan.end_angles.insert(
      plan.end_angles.end(), c.fallback_angles_deg.begin(), c.fallback_angles_deg.end());
  // Inward: end lip target back toward the start target, horizontal only (zero if they meet).
  tf2::Vector3 inward = start_goal - end_goal;
  inward.setZ(0);
  inward = inward.length() > 1e-9 ? inward.normalized() : tf2::Vector3(0, 0, 0);
  for (double a : plan.end_angles) {
    const tf2::Vector3 end = b->tcp_for(end_goal, a);
    const double raise = b->raise_at(end, c.approach_margin);
    const double lift = std::max(c.sweep_lift, raise);
    const tf2::Quaternion tilted = b->tilt(a) * b->hand;
    plan.ends.push_back(to_pose(end, tilted));
    const double mid_angle = (c.sweep_start_angle_deg + a) / 2;
    plan.sweep_mids.push_back(
        to_pose(b->tcp_for(mid_goal, mid_angle), b->tilt(mid_angle) * b->hand));
    plan.lift_mids.push_back(
        to_pose(end + tf2::Vector3(0, 0, lift / 2), tilted.slerp(b->hand, .5)));
    plan.lifts.push_back(to_pose(end + tf2::Vector3(0, 0, lift), b->hand));
    plan.uprights.push_back(to_pose(end, b->hand));
    plan.rises.push_back(to_pose(
        end + tf2::Vector3(0, 0, c.sweep_rise) + inward * c.sweep_rise_inward,
        tilted.slerp(b->hand, c.sweep_rise_untilt)));
    plan.end_raises.push_back(raise);
  }
  return plan;
}
} // namespace demo_1f
