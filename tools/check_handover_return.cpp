// Offline check: right retreat + return after the menu 3 release as one path. Read-only, never moves.
#include "demo_1f/motions/common/cup_scene.hpp"
#include "demo_1f/runtime/config.hpp"
#include "demo_1f/runtime/execution/trajectory_smoother.hpp"
#include <geometric_shapes/shapes.h>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <moveit_msgs/srv/get_position_ik.hpp>
#include <rclcpp/parameter_client.hpp>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace {
using namespace std::chrono_literals;
using demo_1f::Config;
using demo_1f::JointRows;
using demo_1f::SmoothPath;
using demo_1f::Step;
using Scene = planning_scene::PlanningScene;
using State = moveit::core::RobotState;
using Values = std::vector<double>;
using Segments = std::vector<moveit_msgs::msg::RobotTrajectory>;

struct Options {
  std::string config_node{"/handover_demo"};
  Values fractions{1.0, 0.75, 0.5, 0.0}; // Part of the retreat kept as a knot; 0 = straight to the via.
  Values cup_dx{-0.05, -0.025, 0.0, 0.025}, cup_dy{-0.025, 0.0, 0.025};
  Values cup_grip{0.2, 0.3, 0.4, 0.5, 0.8}; // Left gripper while it holds the cup (menu 9 -> 0).
  bool live_cup{false}; // Menu 9 -> 0 only, with the cup attached to the left hand.
  Values cup_exit{80, 90, 100, 110, 120, 130, 140, 160, 200}; // mm straight out before turning home.
  Values left_carry; // Left joints at the PLACE_CARRY target (menu 9 -> 0 pair check).
  Values cup; // Cup BODY (cup middle) instead of the scene cup.
};

Values numbers(const std::string & text) {
  Values values;
  std::stringstream in(text);
  std::string item;
  while (std::getline(in, item, ',')) values.push_back(std::stod(item));
  if (values.empty()) throw std::invalid_argument("Expected comma-separated numbers");
  return values;
}

Options parse(const std::vector<std::string> & args) {
  Options options;
  for (size_t i = 1; i < args.size(); ++i) {
    const auto name = args[i];
    if (name == "--live-cup") {
      options.live_cup = true;
      continue;
    }
    if (i + 1 >= args.size()) throw std::invalid_argument("Missing value for " + name);
    const auto value = args[++i];
    if (name == "--config-node") options.config_node = value;
    else if (name == "--fractions") options.fractions = numbers(value);
    else if (name == "--cup-dx") options.cup_dx = numbers(value);
    else if (name == "--cup-dy") options.cup_dy = numbers(value);
    else if (name == "--cup-exit") options.cup_exit = numbers(value);
    else if (name == "--left-carry") options.left_carry = numbers(value);
    else if (name == "--cup-grip") options.cup_grip = numbers(value);
    else if (name == "--cup") options.cup = numbers(value);
    else throw std::invalid_argument("Unknown argument: " + name);
  }
  if (!options.left_carry.empty() && options.left_carry.size() != 7) {
    throw std::invalid_argument("--left-carry needs 7 joints");
  }
  if (!options.cup.empty() && options.cup.size() != 3) throw std::invalid_argument("--cup needs x,y,z");
  return options;
}

template<class Future>
void wait(const rclcpp::Node::SharedPtr & node, Future & future, double seconds) {
  if (rclcpp::spin_until_future_complete(node, future, std::chrono::duration<double>(seconds)) !=
      rclcpp::FutureReturnCode::SUCCESS) {
    throw std::runtime_error("Read request timed out or was interrupted");
  }
}

Step find_step(const Config & config, const std::string & sequence, const std::string & name) {
  for (const auto & step : config.motion_sequences.at(sequence).steps) {
    if (step.name == name) return step;
  }
  throw std::runtime_error("Missing step " + sequence + "/" + name);
}

double time_of(const trajectory_msgs::msg::JointTrajectoryPoint & point) {
  return rclcpp::Duration(point.time_from_start).seconds();
}

double duration_of(const SmoothPath & path) {
  return time_of(path.trajectory.joint_trajectory.points.back());
}

// Straight joint segments, as TrajectoryExecutor::prepare_side.
Segments lines(const std::vector<std::string> & joints, Values from, const std::vector<Values> & targets) {
  Segments segments;
  for (const auto & target : targets) {
    moveit_msgs::msg::RobotTrajectory segment;
    segment.joint_trajectory.joint_names = joints;
    trajectory_msgs::msg::JointTrajectoryPoint first, last;
    first.positions = from;
    last.positions = target;
    segment.joint_trajectory.points = {first, last};
    segments.push_back(segment);
    from = target;
  }
  return segments;
}

void set(State & state, const std::vector<std::string> & joints, const Values & values) {
  for (size_t i = 0; i < joints.size(); ++i) state.setVariablePosition(joints[i], values.at(i));
}

Values blend(const Values & a, const Values & b, double u) {
  Values out;
  for (size_t i = 0; i < a.size(); ++i) out.push_back(a[i] + u * (b[i] - a[i]));
  return out;
}

JointRows straight_rows(const Values & from, const Values & to, double step) {
  double span = 0;
  for (size_t i = 0; i < from.size(); ++i) span = std::max(span, std::abs(to[i] - from[i]));
  const size_t count = std::max<size_t>(1, std::ceil(span / step));
  JointRows rows;
  for (size_t i = 0; i <= count; ++i) rows.push_back(blend(from, to, double(i) / count));
  return rows;
}

// Smooth and validate with the runtime code; "" when the path is usable.
std::string build(const Config & config, const Scene & scene, const State & start,
    const Segments & segments, const std::vector<Step> & steps, SmoothPath & path) {
  try {
    path = demo_1f::smooth_segments(segments, steps, config, scene.getRobotModel());
    auto local = scene.diff();
    local->setCurrentState(start);
    demo_1f::validate_smooth_path(path, steps, config, *local);
  } catch (const std::exception & error) {
    return error.what();
  }
  return {};
}

// Speed, reversals, retreat line and world clearance of the right arm path.
void report(const Config & config, const Scene & scene, const State & start, const SmoothPath & path,
    const Values & retreat) {
  const auto & arm = config.arms.at("right");
  const auto & points = path.trajectory.joint_trajectory.points;
  const auto frame = scene.getFrameTransform(config.planning_frame).inverse();
  auto state = start;
  const auto tcp = [&](const Values & q) {
    set(state, arm.joints, q);
    state.update();
    return Eigen::Vector3d(frame * state.getGlobalLinkTransform(arm.tcp).translation());
  };
  const Eigen::Vector3d origin = tcp(points.front().positions);
  const Eigen::Vector3d back = tcp(retreat) - origin;
  const double length = back.norm();
  double speed_min = std::numeric_limits<double>::infinity(), speed_at = 0;
  double tcp_min = std::numeric_limits<double>::infinity(), tcp_at = 0, farthest = 0;
  Eigen::Vector3d previous = Eigen::Vector3d::Zero();
  double previous_t = 0;
  bool leaving = true; // Still moving out along the retreat line.
  size_t mark = 0;
  const Values marks{0.01, 0.02, 0.03, 0.04, 0.05};
  std::ostringstream profile;
  profile << std::fixed << std::setprecision(1);
  double nearest = std::numeric_limits<double>::infinity(), nearest_at = 0, last = -1;
  std::string object;
  collision_detection::DistanceRequest request;
  request.group_name = arm.group;
  request.enableGroup(scene.getRobotModel());
  request.acm = &scene.getAllowedCollisionMatrix();
  request.enable_signed_distance = true;
  request.type = collision_detection::DistanceRequestType::GLOBAL;
  const double total = duration_of(path);
  for (const auto & point : points) {
    const double t = time_of(point);
    const Eigen::Vector3d moved = tcp(point.positions) - origin;
    const double along = moved.dot(back) / length;
    if (along < farthest - 0.002) leaving = false;
    farthest = std::max(farthest, along);
    while (leaving && mark < marks.size() && along >= marks[mark] - 1e-4) {
      const Eigen::Vector3d off = (moved - along * back / length) * 1000;
      profile << ' ' << marks[mark] * 1000 << "mm@" << t << "s:" << off.norm() << " (" << off.x()
              << ',' << off.y() << ',' << off.z() << ')';
      ++mark;
    }
    if (t > 0.1 * total && t < 0.9 * total && t > previous_t) {
      const double tcp_speed = (moved - previous).norm() / (t - previous_t);
      if (tcp_speed < tcp_min) tcp_min = tcp_speed, tcp_at = t;
    }
    previous = moved;
    previous_t = t;
    double speed = 0;
    for (const double v : point.velocities) speed += v * v;
    speed = std::sqrt(speed);
    if (t > 0.1 * total && t < 0.9 * total && speed < speed_min) speed_min = speed, speed_at = t;
    if (last < 0 || t - last >= 0.05) {
      last = t;
      collision_detection::DistanceResult result;
      scene.getCollisionEnv()->distanceRobot(request, result, state);
      const auto & hit = result.minimum_distance;
      if (hit.distance < nearest) {
        nearest = hit.distance;
        nearest_at = t;
        object = hit.link_names[0] + " / " + hit.link_names[1];
      }
    }
  }
  std::string reversing;
  for (size_t j = 0; j < arm.joints.size(); ++j) {
    int sign = 0;
    for (const auto & point : points) {
      const double v = point.velocities[j];
      if (std::abs(v) < 1e-3) continue;
      const int now = v > 0 ? 1 : -1;
      if (sign != 0 && now != sign) {
        reversing += " j" + std::to_string(j + 1) + "@" + std::to_string(time_of(point)).substr(0, 4) + "s";
      }
      sign = now;
    }
  }
  std::cout << "  duration " << total << " s, retreat line " << length * 1000 << " mm, farthest along it "
            << farthest * 1000 << " mm\n  off the retreat line:" << profile.str()
            << "\n  slowest joints " << speed_min << " rad/s at " << speed_at << " s, TCP "
            << tcp_min * 1000 << " mm/s at " << tcp_at << " s, reversing:"
            << (reversing.empty() ? " none" : reversing) << "\n  world clearance " << nearest * 1000
            << " mm at " << nearest_at << " s (" << object << ")\n";
}

struct Shape {
  double duration{0}, joint_min{0}, tcp_min{0}, tcp_at{0}, tcp_length{0}, tcp_ratio{0}, turn{0}, turn_ratio{0};
  std::string reversing;
};

// How direct the right TCP motion is: 1.0 = straight line / shortest turn.
Shape shape_of(const Config & config, const Scene & scene, const State & start, const SmoothPath & path) {
  const auto & arm = config.arms.at("right");
  const auto & points = path.trajectory.joint_trajectory.points;
  auto state = start;
  const auto pose = [&](const Values & q) {
    set(state, arm.joints, q);
    state.update();
    return Eigen::Isometry3d(state.getGlobalLinkTransform(arm.tcp));
  };
  const auto turn_between = [](const Eigen::Isometry3d & a, const Eigen::Isometry3d & b) {
    return Eigen::AngleAxisd(a.rotation().transpose() * b.rotation()).angle();
  };
  Shape out;
  out.duration = duration_of(path);
  out.joint_min = out.tcp_min = std::numeric_limits<double>::infinity();
  const auto first = pose(points.front().positions);
  auto previous = first;
  double previous_t = 0;
  for (size_t i = 1; i < points.size(); ++i) {
    const double t = time_of(points[i]);
    const auto now = pose(points[i].positions);
    const double moved = (now.translation() - previous.translation()).norm();
    out.tcp_length += moved;
    out.turn += turn_between(previous, now);
    if (t > 0.1 * out.duration && t < 0.9 * out.duration && t > previous_t) {
      if (moved / (t - previous_t) < out.tcp_min) out.tcp_min = moved / (t - previous_t), out.tcp_at = t;
      double speed = 0;
      for (const double v : points[i].velocities) speed += v * v;
      out.joint_min = std::min(out.joint_min, std::sqrt(speed));
    }
    previous = now;
    previous_t = t;
  }
  out.tcp_ratio = out.tcp_length / std::max(1e-6, (previous.translation() - first.translation()).norm());
  out.turn_ratio = out.turn / std::max(1e-6, turn_between(first, previous));
  for (size_t j = 0; j < arm.joints.size(); ++j) {
    int sign = 0;
    for (const auto & point : points) {
      const double v = point.velocities[j];
      if (std::abs(v) < 1e-3) continue;
      const int now = v > 0 ? 1 : -1;
      if (sign != 0 && now != sign) out.reversing += "j" + std::to_string(j + 1) + ' ';
      sign = now;
    }
  }
  return out;
}

void print_shape(const Shape & s) {
  std::cout << s.duration << " s, TCP path " << s.tcp_ratio << "x straight, turn " << s.turn_ratio
            << "x shortest, TCP min " << s.tcp_min * 1000 << " mm/s at " << s.tcp_at << " s, joints min "
            << s.joint_min << ", reversing: " << (s.reversing.empty() ? "none" : s.reversing);
}

// Smallest left-right link distance over every pair of rows; other links are ignored.
void arm_distance(const Config & config, const Scene & scene, const State & start,
    const JointRows & left, const JointRows & right) {
  const auto model = scene.getRobotModel();
  std::map<std::string, std::set<std::string>> links;
  for (const auto & [side, arm] : config.arms) {
    for (const auto * link : model->getJointModel(arm.joints.front())->getDescendantLinkModels()) {
      links[side].insert(link->getName());
    }
  }
  collision_detection::AllowedCollisionMatrix only(model->getLinkModelNames(), true);
  for (const auto & a : links.at("left")) {
    for (const auto & b : links.at("right")) only.setEntry(a, b, false);
  }
  collision_detection::DistanceRequest request;
  request.group_name = config.coordinated_group;
  request.enableGroup(model);
  request.acm = &only;
  request.enable_signed_distance = true;
  request.type = collision_detection::DistanceRequestType::GLOBAL;
  auto state = start;
  double nearest = std::numeric_limits<double>::infinity();
  std::string where;
  for (size_t a = 0; a < left.size(); a += 2) {
    for (size_t b = 0; b < right.size(); b += 2) {
      set(state, config.arms.at("left").joints, left[a]);
      set(state, config.arms.at("right").joints, right[b]);
      state.update();
      collision_detection::DistanceResult result;
      scene.getCollisionEnv()->distanceSelf(request, result, state);
      const auto & hit = result.minimum_distance;
      if (hit.distance < nearest) {
        nearest = hit.distance;
        where = "left " + std::to_string(a) + "/" + std::to_string(left.size()) + ", right " +
                std::to_string(b) + "/" + std::to_string(right.size()) + ", " + hit.link_names[0] +
                " / " + hit.link_names[1];
      }
    }
  }
  std::cout << "    arm distance over all pairs " << nearest * 1000 << " mm (" << where << ")\n";
}

bool pairs(const Config & config, const Scene & scene, const State & start, const std::string & label,
    const JointRows & left, const JointRows & right, bool quiet = false) {
  auto local = scene.diff();
  local->setCurrentState(start);
  size_t count = 0;
  const auto begin = std::chrono::steady_clock::now();
  const auto hit = demo_1f::check_path_pairs(*local, config, config.arms.at("left").joints, left,
      config.arms.at("right").joints, right, count);
  const double seconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
  if (quiet && hit.empty()) return true;
  std::cout << "    " << label << ": " << (hit.empty() ? "clear" : "COLLISION " + hit) << " (" << count
            << " pairs, " << seconds << " s)\n";
  return hit.empty();
}

// Joints that bring an arm's TCP to a planning-frame pose (x y z qx qy qz qw), from nearby joints.
Values place_tcp(const Config & config, const Scene & scene, const State & start, const std::string & side,
    const Values & from, const Values & target) {
  const auto & arm = config.arms.at(side);
  const auto * group = scene.getRobotModel()->getJointModelGroup(arm.group);
  const auto * tip = scene.getRobotModel()->getLinkModel(arm.tcp);
  auto state = start;
  set(state, arm.joints, from);
  Eigen::Isometry3d goal = Eigen::Isometry3d::Identity();
  goal.translation() = Eigen::Vector3d(target[0], target[1], target[2]);
  goal.linear() = Eigen::Quaterniond(target[6], target[3], target[4], target[5]).normalized().matrix();
  goal = scene.getFrameTransform(config.planning_frame) * goal;
  for (int i = 0; i < 100; ++i) {
    state.update();
    const Eigen::Isometry3d now = state.getGlobalLinkTransform(tip);
    const Eigen::AngleAxisd turn(Eigen::Matrix3d(goal.linear() * now.linear().transpose()));
    Eigen::Matrix<double, 6, 1> error;
    error << goal.translation() - now.translation(), turn.angle() * turn.axis();
    if (error.norm() < 1e-6) {
      Values joints;
      for (const auto & name : arm.joints) joints.push_back(state.getVariablePosition(name));
      return joints;
    }
    // getJacobian is in the group root frame; rotate the world error into it.
    Eigen::MatrixXd jacobian;
    if (!state.getJacobian(group, tip, Eigen::Vector3d::Zero(), jacobian)) break;
    const auto * root = group->getJointModels().front()->getParentLinkModel();
    if (root) {
      const Eigen::Matrix3d r = state.getGlobalLinkTransform(root).linear().transpose();
      error.head<3>() = (r * error.head<3>()).eval();
      error.tail<3>() = (r * error.tail<3>()).eval();
    }
    const Eigen::MatrixXd damped =
        jacobian * jacobian.transpose() + 1e-6 * Eigen::MatrixXd::Identity(6, 6);
    const Eigen::VectorXd delta = jacobian.transpose() * damped.ldlt().solve(error);
    Eigen::VectorXd q;
    state.copyJointGroupPositions(group, q);
    state.setJointGroupPositions(group, Eigen::VectorXd(q + delta));
  }
  throw std::runtime_error("No joints found for the " + side + " TCP pose");
}

// Where a failed path first collides.
void first_collision(const Scene & scene, const State & start, const std::string & group,
    const std::vector<std::string> & joints, const SmoothPath & path) {
  collision_detection::CollisionRequest request;
  request.group_name = group;
  request.contacts = true;
  request.max_contacts = 5;
  auto state = start;
  double first = -1, last = -1;
  std::string where;
  for (const auto & point : path.trajectory.joint_trajectory.points) {
    set(state, joints, point.positions);
    state.update();
    collision_detection::CollisionResult result;
    scene.checkCollision(request, result, state);
    if (!result.collision) continue;
    last = time_of(point);
    if (first >= 0) continue;
    first = last;
    for (const auto & contact : result.contacts) {
      where += ' ' + contact.first.first + " / " + contact.first.second + ';';
    }
  }
  if (first >= 0) std::cout << "    colliding from " << first << " s to " << last << " s:" << where << '\n';
}

// Smallest distance from the right arm's links to the cup held by the left hand.
double cup_gap(const Config & config, const Scene & scene, const State & state, std::string & where) {
  const auto model = scene.getRobotModel();
  collision_detection::AllowedCollisionMatrix only(model->getLinkModelNames(), true);
  only.setEntry("demo_place_cup", model->getLinkModelNames(), true);
  const auto & joint = config.arms.at("right").joints.front();
  for (const auto * link : model->getJointModel(joint)->getDescendantLinkModels()) {
    only.setEntry("demo_place_cup", link->getName(), false);
  }
  collision_detection::DistanceRequest request;
  request.group_name = config.coordinated_group;
  request.enableGroup(model);
  request.acm = &only;
  request.enable_signed_distance = true;
  request.type = collision_detection::DistanceRequestType::GLOBAL;
  collision_detection::DistanceResult result;
  scene.getCollisionEnv()->distanceSelf(request, result, state);
  where = result.minimum_distance.link_names[0] + " / " + result.minimum_distance.link_names[1];
  return result.minimum_distance.distance;
}

// Menu 9 -> 0 with the live cup in the left hand: how far straight out before turning home.
int cup_exit_check(const Config & config, const Scene & scene, const Options & options) {
  const auto & right = config.arms.at("right");
  const auto & left = config.arms.at("left");
  auto start = scene.getCurrentState();
  start.zeroVelocities();
  start.zeroAccelerations();
  start.update();
  const auto * cup = start.getAttachedBody("demo_place_cup");
  if (!cup || cup->getAttachedLinkName() != left.tcp) {
    throw std::runtime_error("demo_place_cup must be attached to the left hand (run menu 9 first)");
  }
  const Step insert = find_step(config, "cup_left_to_right_continuous", "cup_insert_joint");
  const Step cup_ready = find_step(config, "cup_left_to_right", "cup_ready");
  const Step home = find_step(config, "cup_right_return", "giver_home");
  Values left_now;
  for (const auto & name : left.joints) left_now.push_back(start.getVariablePosition(name));
  std::cout << "\nCUP EXIT (live cup on the left hand)\n  left gripper "
            << start.getVariablePosition(left.gripper_joint) << ", right gripper "
            << start.getVariablePosition(right.gripper_joint) << ", left joints";
  for (const double q : left_now) std::cout << ' ' << q;
  const auto frame = scene.getFrameTransform(config.planning_frame).inverse();
  const auto cup_pose = frame * cup->getGlobalCollisionBodyTransforms().front();
  std::cout << "\n  cup centre " << cup_pose.translation().transpose() << '\n';
  for (const auto & shape : cup->getShapes()) {
    if (const auto * c = dynamic_cast<const shapes::Cylinder *>(shape.get())) {
      std::cout << "  cup model radius " << c->radius * 1000 << " mm, height " << c->length * 1000 << " mm\n";
    }
  }
  const auto tcp = [&](const Values & q) {
    auto state = start;
    set(state, right.joints, q);
    state.update();
    return Eigen::Isometry3d(frame * state.getGlobalLinkTransform(right.tcp));
  };
  set(start, right.joints, insert.right_target);
  start.update();
  const auto from = tcp(insert.right_target);
  const Eigen::Vector3d out_line = tcp(cup_ready.right_target).translation() - from.translation();
  const Eigen::Vector3d direction = out_line.normalized();
  const Eigen::Quaterniond turn(from.linear());
  Values seed = cup_ready.right_target;
  for (const double mm : options.cup_exit) {
    std::cout << "  exit " << mm << " mm: ";
    Values knot;
    try {
      const Eigen::Vector3d at = from.translation() + direction * mm / 1000;
      knot = mm == 80 ? cup_ready.right_target
                      : place_tcp(config, scene, start, "right", seed,
                            {at.x(), at.y(), at.z(), turn.x(), turn.y(), turn.z(), turn.w()});
    } catch (const std::exception & error) {
      std::cout << error.what() << '\n';
      continue;
    }
    seed = knot;
    Step out = home;
    out.name = "cup_exit";
    out.target = knot;
    out.velocity_scale = insert.velocity_scale;
    out.acceleration_scale = insert.acceleration_scale;
    out.endpoints_only = out.exit_along_line = true;
    out.strict_objects.clear();
    Step back = home;
    back.strict_objects = {"demo_place_cup"};
    SmoothPath path;
    const auto failure = build(config, scene, start,
        lines(right.joints, insert.right_target, {knot, home.target}), {out, back}, path);
    std::cout << (failure.empty() ? "OK" : "FAIL " + failure) << '\n';
    if (path.segment_end_times.empty()) continue;
    std::cout << "    knot";
    for (const double q : knot) std::cout << ' ' << std::setprecision(6) << q << std::setprecision(3);
    const double gate = path.segment_end_times.front();
    double off = 0, exit_gap = 1e9, home_gap = 1e9, home_at = 0, knot_gap = 0;
    std::string exit_where, home_where, where;
    double last = -1;
    auto state = start;
    for (const auto & point : path.trajectory.joint_trajectory.points) {
      const double t = time_of(point);
      set(state, right.joints, point.positions);
      state.update();
      if (t <= gate + 1e-6) {
        const Eigen::Vector3d moved =
            Eigen::Vector3d((frame * state.getGlobalLinkTransform(right.tcp)).translation()) - from.translation();
        off = std::max(off, (moved - moved.dot(direction) * direction).norm());
      }
      if (last >= 0 && t - last < 0.02) continue;
      last = t;
      const double gap = cup_gap(config, scene, state, where);
      if (t <= gate + 1e-6) {
        if (gap < exit_gap) exit_gap = gap, exit_where = where;
        knot_gap = gap;
      } else if (gap < home_gap) {
        home_gap = gap, home_at = t, home_where = where;
      }
    }
    std::cout << "\n    knot at " << gate << " s, off the TCP line " << off * 1000
              << " mm; cup gap: straight part min " << exit_gap * 1000 << " mm (" << exit_where
              << "), at the knot " << knot_gap * 1000 << " mm, home part min " << home_gap * 1000
              << " mm at " << home_at << " s (" << home_where << ")\n    ";
    print_shape(shape_of(config, scene, start, path));
    std::cout << '\n';
    if (!failure.empty() || options.left_carry.empty()) continue;
    pairs(config, scene, start, "PLACE_CARRY beside the whole right path",
        straight_rows(left_now, options.left_carry, config.side_pair_step),
        demo_1f::sample_joint_path(path.trajectory.joint_trajectory, config.side_pair_step));
  }
  return 0;
}

int run(const rclcpp::Node::SharedPtr & node, const Options & options) {
  // Live configuration and model, as compare_return_paths.
  auto parameters = std::make_shared<rclcpp::SyncParametersClient>(node, options.config_node);
  if (!parameters->wait_for_service(10s)) throw std::runtime_error("Configuration node unavailable");
  const auto names = parameters->list_parameters({}, 0, 10s).names;
  const auto values = parameters->get_parameters(names, 10s);
  if (names.empty() || values.size() != names.size()) throw std::runtime_error("Incomplete parameters");
  std::map<std::string, rclcpp::Parameter> snapshot;
  for (const auto & value : values) snapshot.emplace(value.get_name(), value);
  rclcpp::NodeOptions node_options;
  node_options.use_global_arguments(false).parameter_overrides(values);
  node_options.start_parameter_services(false).start_parameter_event_publisher(false);
  auto settings = std::make_shared<rclcpp::Node>("handover_return_settings", node_options);
  const demo_1f::SpeedConfig speeds(*settings);
  const auto config = demo_1f::load_config(*settings, speeds);
  const auto approach = demo_1f::load_approach_config(*settings, speeds);
  const auto urdf = urdf::parseURDF(snapshot.at("robot_description").as_string());
  auto semantic = std::make_shared<srdf::Model>();
  if (!urdf || !semantic->initString(*urdf, snapshot.at("robot_description_semantic").as_string())) {
    throw std::runtime_error("Invalid live robot model");
  }
  auto model = std::make_shared<moveit::core::RobotModel>(urdf, semantic);

  const Step open = find_step(config, "right_to_left", "open_approach");
  const Step release = find_step(config, "right_to_left", "giver_release");
  const Step close = find_step(config, "right_to_left", "receiver_close");
  const Step retreat = find_step(config, "right_to_left", "retreat_together");
  const Step via = find_step(config, "right_return", "giver_home_via");
  const Step new_via = find_step(config, "handover_right_return", "giver_home_via");
  const Step home = find_step(config, "right_return", "giver_home");
  const auto & left = config.arms.at("left");
  const auto & right = config.arms.at("right");

  auto client = node->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
  if (!client->wait_for_service(10s)) throw std::runtime_error("Planning scene unavailable");
  auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
  request->components.components = 1023;
  auto pending = client->async_send_request(request);
  wait(node, pending, 10);
  const auto message = pending.get()->scene;
  std::cout << std::fixed << std::setprecision(3);
  bool table = false, basket = false;
  for (const auto & object : message.world.collision_objects) {
    table = table || object.id == "demo_table";
    basket = basket || object.id.rfind("basket_wall_", 0) == 0;
    std::cout << "world_object " << object.id << " xyz=" << object.pose.position.x << ','
              << object.pose.position.y << ',' << object.pose.position.z << '\n';
  }
  if (!table || !basket) throw std::runtime_error("Scene lacks demo_table or basket_wall_*");
  auto scene = std::make_shared<Scene>(model);
  if (message.is_diff || message.robot_state.is_diff || !scene->setPlanningSceneMsg(message)) {
    throw std::runtime_error("A complete planning scene is required");
  }
  if (!scene->knowsFrameTransform(config.planning_frame)) throw std::runtime_error("Unknown planning frame");
  if (options.live_cup) return cup_exit_check(config, *scene, options);
  if (!message.robot_state.attached_collision_objects.empty()) {
    throw std::runtime_error("An object is attached; empty the hands first");
  }

  // Configured state right after the giver release (the held cell is not modelled).
  auto start = scene->getCurrentState();
  set(start, left.joints, open.left_target);
  set(start, right.joints, open.right_target);
  for (const auto * step : {&release, &close}) {
    const auto & joint = config.arms.at(step->arm).gripper_joint;
    const double position = step->target.at(0);
    start.setJointPositions(joint, &position);
    std::cout << "gripper " << joint << '=' << position << " (" << step->name << ")\n";
  }
  start.zeroVelocities();
  start.zeroAccelerations();
  start.update();
  collision_detection::CollisionRequest contact_request;
  contact_request.group_name = config.coordinated_group;
  contact_request.contacts = true;
  contact_request.max_contacts = 20;
  collision_detection::CollisionResult contacts;
  scene->checkCollision(contact_request, contacts, start);
  if (contacts.collision) {
    std::cout << "START_IN_COLLISION";
    for (const auto & contact : contacts.contacts) {
      std::cout << "; " << contact.first.first << " / " << contact.first.second;
    }
    std::cout << '\n';
    return 2;
  }

  // One arm's retreat as a joint step with the retreat speed.
  const auto retreat_step = [&](const std::string & side, const Values & target) {
    Step step = home;
    step.name = "retreat";
    step.arm = side;
    step.target = target;
    step.velocity_scale = retreat.velocity_scale;
    step.acceleration_scale = retreat.acceleration_scale;
    return step;
  };

  // Reference: both retreat, stop, then the right arm returns.
  std::cout << "\nTODAY (two paths, stop between)\n";
  auto both = left.joints;
  both.insert(both.end(), right.joints.begin(), right.joints.end());
  const auto joined = [](Values a, const Values & b) {
    a.insert(a.end(), b.begin(), b.end());
    return a;
  };
  SmoothPath path;
  auto failure = build(config, *scene, start,
      lines(both, joined(open.left_target, open.right_target),
          {joined(retreat.left_target, retreat.right_target)}), {retreat}, path);
  const double retreat_seconds = failure.empty() ? duration_of(path) : 0;
  std::cout << "  retreat_together " << (failure.empty() ? "ok" : "FAIL " + failure) << ", "
            << retreat_seconds << " s\n";
  failure = build(config, *scene, start, lines(right.joints, open.right_target, {retreat.right_target}),
      {retreat_step("right", retreat.right_target)}, path);
  if (failure.empty()) report(config, *scene, start, path, retreat.right_target);
  else std::cout << "  right retreat alone FAIL " << failure << '\n';
  auto retreated = start;
  set(retreated, left.joints, retreat.left_target);
  set(retreated, right.joints, retreat.right_target);
  retreated.update();
  failure = build(config, *scene, retreated,
      lines(right.joints, retreat.right_target, {via.target, home.target}), {via, home}, path);
  const double return_seconds = failure.empty() ? duration_of(path) : 0;
  std::cout << "  right_return " << (failure.empty() ? "ok" : "FAIL " + failure) << ", "
            << return_seconds << " s\n  sum " << retreat_seconds + return_seconds
            << " s (waits between them not included)\n";

  // Left paths beside it: its own retreat, then the approach over each cup shift.
  SmoothPath left_retreat;
  failure = build(config, *scene, start, lines(left.joints, open.left_target, {retreat.left_target}),
      {retreat_step("left", retreat.left_target)}, left_retreat);
  std::cout << "  left retreat alone " << (failure.empty() ? "ok" : "FAIL " + failure) << ", "
            << (failure.empty() ? duration_of(left_retreat) : 0) << " s\n";
  if (!failure.empty()) return 2;
  const auto left_rows = demo_1f::sample_joint_path(
      left_retreat.trajectory.joint_trajectory, config.side_pair_step);

  struct Approach {
    std::string label;
    planning_scene::PlanningScenePtr scene;
    JointRows rows;
    Values goal;
    bool nominal{false};
  };
  std::vector<Approach> approaches;
  const std::string cup_id = "demo_place_cup";
  auto base = message;
  auto & objects = base.world.collision_objects;
  auto cup = std::find_if(objects.begin(), objects.end(), [&](const auto & o) { return o.id == cup_id; });
  if (!options.cup.empty()) {
    if (cup != objects.end()) objects.erase(cup);
    moveit_msgs::msg::CollisionObject object;
    object.id = cup_id;
    object.header.frame_id = config.planning_frame;
    object.operation = object.ADD;
    object.pose.orientation.w = 1;
    shape_msgs::msg::SolidPrimitive cylinder;
    cylinder.type = cylinder.CYLINDER;
    cylinder.dimensions = {approach.cup_height, approach.scene_radius};
    geometry_msgs::msg::Pose body;
    body.position.x = options.cup[0];
    body.position.y = options.cup[1];
    body.position.z = options.cup[2];
    body.orientation.w = 1;
    object.primitives.push_back(cylinder);
    object.primitive_poses.push_back(body);
    objects.push_back(object);
  } else if (cup == objects.end()) {
    throw std::runtime_error("No demo_place_cup in the scene: run menu 4 once or pass --cup x,y,z");
  } else if (cup->header.frame_id != config.planning_frame) {
    throw std::runtime_error("demo_place_cup is not in " + config.planning_frame);
  }
  auto ik_client = node->create_client<moveit_msgs::srv::GetPositionIK>("/compute_ik");
  if (!ik_client->wait_for_service(10s)) throw std::runtime_error("/compute_ik unavailable");
  const auto to_planning = scene->getFrameTransform(config.planning_frame).inverse();
  for (const double dx : options.cup_dx) {
    for (const double dy : options.cup_dy) {
      std::ostringstream label;
      label << "cup dx" << std::showpos << std::lround(dx * 1000) << " dy" << std::lround(dy * 1000);
      auto shifted = base;
      for (auto & object : shifted.world.collision_objects) {
        if (object.id != cup_id) continue;
        object.pose.position.x += dx;
        object.pose.position.y += dy;
      }
      Approach item;
      item.label = label.str();
      item.nominal = std::abs(dx) < 1e-9 && std::abs(dy) < 1e-9;
      item.scene = std::make_shared<Scene>(model);
      if (!item.scene->setPlanningSceneMsg(shifted)) throw std::runtime_error("Cannot load the cup scene");
      // Grid scenes drop hand contacts allowed for the cup by an earlier pick or place.
      item.scene->getAllowedCollisionMatrixNonConst().removeEntry(cup_id);
      const Eigen::Isometry3d body =
          to_planning * item.scene->getWorld()->getObject(cup_id)->global_shape_poses_[0];
      geometry_msgs::msg::Pose pose;
      pose.position.x = body.translation().x();
      pose.position.y = body.translation().y();
      pose.position.z = body.translation().z();
      pose.orientation.w = 1;
      std::string reason;
      auto target = demo_1f::approach_tcp_target(pose, approach, "left", 0.0, reason);
      if (!target) throw std::runtime_error(label.str() + ": " + reason);
      target->orientation = demo_1f::approach_fixed_orientation(approach, "left");
      auto ik_request = std::make_shared<moveit_msgs::srv::GetPositionIK::Request>();
      auto & ik = ik_request->ik_request;
      ik.group_name = left.group;
      ik.ik_link_name = left.tcp;
      ik.avoid_collisions = false;
      ik.timeout = rclcpp::Duration::from_seconds(0.2);
      ik.pose_stamped.header.frame_id = config.planning_frame;
      ik.pose_stamped.pose = *target;
      moveit::core::robotStateToRobotStateMsg(retreated, ik.robot_state);
      auto future = ik_client->async_send_request(ik_request);
      wait(node, future, 5);
      const auto solved = future.get();
      if (solved->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
        std::cout << item.label << ": no IK (" << solved->error_code.val << "), not checked\n";
        continue;
      }
      Values goal;
      const auto & joints = solved->solution.joint_state;
      for (const auto & name : left.joints) {
        const auto found = std::find(joints.name.begin(), joints.name.end(), name);
        if (found == joints.name.end()) throw std::runtime_error("IK solution lacks " + name);
        goal.push_back(joints.position[found - joints.name.begin()]);
      }
      item.rows = straight_rows(retreat.left_target, goal, config.side_pair_step);
      item.goal = goal;
      approaches.push_back(std::move(item));
    }
  }

  // Continuous right path: release pose -> part of the retreat -> via -> home.
  for (const bool straight : {false, true}) for (const double fraction : options.fractions) {
    if (straight && fraction <= 0) continue;
    const auto knot = blend(open.right_target, retreat.right_target, fraction);
    std::vector<Step> steps;
    std::vector<Values> targets;
    if (fraction > 0) {
      steps.push_back(retreat_step("right", knot));
      steps.back().endpoints_only = steps.back().exit_along_line = straight;
      targets.push_back(knot);
    }
    steps.push_back(new_via);
    steps.push_back(home);
    targets.push_back(new_via.target);
    targets.push_back(home.target);
    std::cout << "\nCONTINUOUS " << (straight ? "straight exit" : "blended")
              << ", retreat fraction " << fraction << '\n';
    path = SmoothPath();
    failure = build(config, *scene, start, lines(right.joints, open.right_target, targets), steps, path);
    if (path.trajectory.joint_trajectory.points.empty() || !failure.empty()) {
      std::cout << "  FAIL " << failure << '\n';
      continue;
    }
    report(config, *scene, start, path, retreat.right_target);
    const auto rows =
        demo_1f::sample_joint_path(path.trajectory.joint_trajectory, config.side_pair_step);
    std::cout << "  left arm pairs:\n";
    pairs(config, *scene, start, "left retreat", left_rows, rows);
    arm_distance(config, *scene, start, left_rows, rows);
    size_t clear = 0;
    for (const auto & item : approaches) {
      clear += pairs(config, *item.scene, start, item.label, item.rows, rows, true) ? 1 : 0;
      if (item.nominal) arm_distance(config, *item.scene, start, item.rows, rows);
    }
    std::cout << "  approaches clear " << clear << '/' << approaches.size() << " (of "
              << options.cup_dx.size() * options.cup_dy.size() << " cup shifts)\n";
  }
  // Menu 3 -> 4 left arm without a stop: retreat + approach as one path, or the approach alone.
  std::cout << "\nLEFT 3 -> 4 (right path = straight exit, new via)\n";
  {
    auto out = retreat_step("right", retreat.right_target);
    out.endpoints_only = out.exit_along_line = true;
    path = SmoothPath();
    failure = build(config, *scene, start,
        lines(right.joints, open.right_target, {retreat.right_target, new_via.target, home.target}),
        {out, new_via, home}, path);
    if (!failure.empty()) {
      std::cout << "  right path FAIL " << failure << '\n';
    } else {
      const auto right_rows =
          demo_1f::sample_joint_path(path.trajectory.joint_trajectory, config.side_pair_step);
      const auto tcp_at = [&](const Values & q) {
        auto state = start;
        set(state, left.joints, q);
        state.update();
        return Eigen::Vector3d(scene->getFrameTransform(config.planning_frame).inverse() *
                               state.getGlobalLinkTransform(left.tcp).translation());
      };
      const Eigen::Vector3d origin = tcp_at(open.left_target);
      const Eigen::Vector3d away = (tcp_at(retreat.left_target) - origin).normalized();
      const std::vector<std::string> kinds{"retreat + approach", "approach alone"};
      for (const auto & kind : kinds) {
        const bool joined = kind == kinds.front();
        size_t built = 0, clear = 0;
        double shortest = 1e9, longest = 0;
        std::string first_failure;
        for (const auto & item : approaches) {
          auto travel = home;
          travel.name = "approach";
          travel.arm = "left";
          travel.target = item.goal;
          travel.velocity_scale = approach.travel_scale;
          travel.acceleration_scale = approach.travel_acceleration;
          auto first = retreat_step("left", retreat.left_target);
          first.endpoints_only = first.exit_along_line = true;
          std::vector<Step> steps{travel};
          std::vector<Values> targets{item.goal};
          if (joined) {
            steps.insert(steps.begin(), first);
            targets.insert(targets.begin(), retreat.left_target);
          }
          SmoothPath left_path;
          const auto why = build(config, *item.scene, start, lines(left.joints, open.left_target, targets),
              steps, left_path);
          if (!why.empty()) {
            if (first_failure.empty()) first_failure = item.label + ": " + why;
            continue;
          }
          ++built;
          shortest = std::min(shortest, duration_of(left_path));
          longest = std::max(longest, duration_of(left_path));
          const auto rows =
              demo_1f::sample_joint_path(left_path.trajectory.joint_trajectory, config.side_pair_step);
          clear += pairs(config, *item.scene, start, item.label, rows, right_rows, true) ? 1 : 0;
          if (!item.nominal) continue;
          double off = 0;
          std::ostringstream profile;
          profile << std::fixed << std::setprecision(1);
          size_t mark = 0;
          const Values marks{0.005, 0.01, 0.02, 0.03, 0.04};
          for (const auto & point : left_path.trajectory.joint_trajectory.points) {
            const Eigen::Vector3d moved = tcp_at(point.positions) - origin;
            const double along = moved.dot(away);
            off = (moved - along * away).norm();
            while (mark < marks.size() && moved.norm() >= marks[mark]) {
              profile << ' ' << marks[mark] * 1000 << "mm:along " << along * 1000 << " off " << off * 1000;
              ++mark;
            }
          }
          std::cout << "  " << kind << " nominal " << duration_of(left_path) << " s;" << profile.str() << '\n';
          arm_distance(config, *item.scene, start, rows, right_rows);
        }
        std::cout << "  " << kind << ": path ok " << built << '/' << approaches.size() << ", pairs clear " << clear
                  << ", duration " << (built ? shortest : 0) << '-' << longest << " s"
                  << (first_failure.empty() ? "" : "; first failure " + first_failure) << '\n';
      }
    }
  }

  // Menu 0 right return, as the reference shape (start = cup_ready).
  std::cout << "\nMENU 0 reference (cup_ready -> home): ";
  const Step cup_ready = find_step(config, "cup_left_to_right", "cup_ready");
  const Step cup_home = find_step(config, "cup_right_return", "giver_home");
  try {
    const auto reference = demo_1f::smooth_segments(
        lines(right.joints, cup_ready.right_target, {cup_home.target}), {cup_home}, config, model);
    print_shape(shape_of(config, *scene, start, reference));
    std::cout << '\n';
  } catch (const std::exception & error) {
    std::cout << "FAIL " << error.what() << '\n';
  }

  // Menu 9 -> 0: reverse of the menu 7 approach, insert pose -> cup_ready -> home (no cup modelled).
  const Step insert = find_step(config, "cup_left_to_right_continuous", "cup_insert_joint");
  const Step lin = find_step(config, "cup_right_to_left_release", "cup_retreat");
  const Step back_insert = find_step(config, "cup_right_to_left_grasp", "cup_insert");
  const auto left_hold = place_tcp(config, *scene, start, "left", insert.left_target, back_insert.target);
  std::cout << "\nMENU 9 -> 0 (insert pose -> cup_ready 80 mm straight -> home)\n";
  const std::vector<std::pair<std::string, Values>> left_poses{
      {"left at menu 7 hold", insert.left_target}, {"left at menu 9 insert", left_hold}};
  for (const auto & [pose_label, left_pose] : left_poses) {
    for (const double grip : options.cup_grip) {
      auto cup_start = start;
      set(cup_start, left.joints, left_pose);
      set(cup_start, right.joints, insert.right_target);
      cup_start.setJointPositions(left.gripper_joint, &grip);
      cup_start.update();
      std::cout << "  [" << pose_label << ", left gripper " << grip << "] ";
      contacts.clear();
      scene->checkCollision(contact_request, contacts, cup_start);
      if (contacts.collision) {
        std::cout << "START_IN_COLLISION";
        for (const auto & contact : contacts.contacts) {
          std::cout << "; " << contact.first.first << " / " << contact.first.second;
        }
        std::cout << " (not evaluated)\n";
        continue;
      }
      std::cout << '\n';
      arm_distance(config, *scene, cup_start, {left_pose}, {insert.right_target});
      const std::vector<std::pair<std::string, const Step *>> speeds_for_exit{
          {"exit at menu 7 insert speed", &insert}, {"exit at cup_retreat speed", &lin}};
      for (const auto & [label, speed] : speeds_for_exit) {
        Step out = cup_home;
        out.name = "cup_exit";
        out.target = cup_ready.right_target;
        out.velocity_scale = speed->velocity_scale;
        out.acceleration_scale = speed->acceleration_scale;
        out.endpoints_only = out.exit_along_line = true;
        path = SmoothPath();
        failure = build(config, *scene, cup_start,
            lines(right.joints, insert.right_target, {cup_ready.right_target, cup_home.target}),
            {out, cup_home}, path);
        std::cout << "  " << label << ": ";
        if (!failure.empty()) {
          std::cout << "FAIL " << failure << '\n';
          first_collision(*scene, cup_start, config.coordinated_group, right.joints, path);
          continue;
        }
        print_shape(shape_of(config, *scene, cup_start, path));
        std::cout << '\n';
        report(config, *scene, cup_start, path, cup_ready.right_target);
        arm_distance(config, *scene, cup_start, {left_pose},
            demo_1f::sample_joint_path(path.trajectory.joint_trajectory, config.side_pair_step));
        if (options.left_carry.empty()) continue;
        const auto carry = straight_rows(left_pose, options.left_carry, config.side_pair_step);
        const auto rows = demo_1f::sample_joint_path(path.trajectory.joint_trajectory, config.side_pair_step);
        pairs(config, *scene, cup_start, "PLACE_CARRY beside the whole right path", carry, rows);
        arm_distance(config, *scene, cup_start, carry, rows);
      }
    }
  }

  // Straight exit, then one via at S + a (H - S): a = p for j1 j4, q for the other joints.
  std::cout << "\nVIA GRID (straight exit 100 %, start-independent via from the retreat pose)\n";
  std::vector<std::pair<std::string, std::vector<Values>>> candidates{
      {"right_return via", {retreat.right_target, via.target, home.target}},
      {"handover via", {retreat.right_target, new_via.target, home.target}},
      {"no via", {retreat.right_target, home.target}}};
  for (const double p : {0.7, 0.8, 0.9, 1.0}) {
    for (const double q : {0.4, 0.5, 0.6, 0.7, 0.8}) {
      Values target;
      for (size_t j = 0; j < right.joints.size(); ++j) {
        const double a = j == 0 || j == 3 ? p : q;
        target.push_back(retreat.right_target[j] + a * (home.target[j] - retreat.right_target[j]));
      }
      std::ostringstream label;
      label << "p" << p << " q" << q;
      candidates.push_back({label.str(), {retreat.right_target, target, home.target}});
    }
  }
  for (const auto & [label, targets] : candidates) {
    std::vector<Step> steps{retreat_step("right", retreat.right_target)};
    steps.back().endpoints_only = steps.back().exit_along_line = true;
    if (targets.size() == 3) steps.push_back(via);
    steps.push_back(home);
    for (size_t i = 0; i < steps.size(); ++i) steps[i].target = targets[i];
    path = SmoothPath();
    failure = build(config, *scene, start, lines(right.joints, open.right_target, targets), steps, path);
    std::cout << "  " << label << ": ";
    if (!failure.empty() || path.trajectory.joint_trajectory.points.empty()) {
      std::cout << "FAIL " << failure.substr(0, 110) << '\n';
      continue;
    }
    print_shape(shape_of(config, *scene, start, path));
    const auto rows =
        demo_1f::sample_joint_path(path.trajectory.joint_trajectory, config.side_pair_step);
    size_t clear = pairs(config, *scene, start, "left retreat", left_rows, rows, true) ? 1 : 0;
    for (const auto & item : approaches) {
      if (item.nominal) clear += pairs(config, *item.scene, start, item.label, item.rows, rows, true) ? 1 : 0;
    }
    collision_detection::DistanceRequest distance;
    distance.group_name = right.group;
    distance.enableGroup(model);
    distance.acm = &scene->getAllowedCollisionMatrix();
    distance.enable_signed_distance = true;
    distance.type = collision_detection::DistanceRequestType::GLOBAL;
    auto state = start;
    double nearest = std::numeric_limits<double>::infinity();
    std::string object;
    double last = -1;
    for (const auto & point : path.trajectory.joint_trajectory.points) {
      if (last >= 0 && time_of(point) - last < 0.05) continue;
      last = time_of(point);
      set(state, right.joints, point.positions);
      state.update();
      collision_detection::DistanceResult result;
      scene->getCollisionEnv()->distanceRobot(distance, result, state);
      if (result.minimum_distance.distance < nearest) {
        nearest = result.minimum_distance.distance;
        object = result.minimum_distance.link_names[0] + " / " + result.minimum_distance.link_names[1];
      }
    }
    std::cout << ", world " << nearest * 1000 << " mm (" << object << "), pairs ok " << clear << "/2\n";
  }
  std::cout << "\nLIMITS: configured start, held cell not modelled; approach = joint line to a"
               " /compute_ik goal (runtime Pilz may pick another branch); pair checks ignore time.\n";
  return 0;
}
} // namespace

int main(int argc, char ** argv) {
  demo_1f::initialize_moveit_logging();
  rclcpp::init(argc, argv);
  int status = 2;
  try {
    const auto options = parse(rclcpp::remove_ros_arguments(argc, argv));
    auto node = std::make_shared<rclcpp::Node>("check_handover_return");
    status = run(node, options);
  } catch (const std::exception & error) {
    std::cerr << "CHECK_INCOMPLETE: " << error.what() << '\n';
  }
  rclcpp::shutdown();
  return status;
}
