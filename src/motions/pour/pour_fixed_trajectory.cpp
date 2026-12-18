#include "demo_1f/motions/pour/pour_fixed_trajectory.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iterator>
#include <limits>
#include <locale>
#include <set>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace demo_1f {
namespace {
using trajectory_msgs::msg::JointTrajectory;
using trajectory_msgs::msg::JointTrajectoryPoint;
constexpr int64_t kNanosecondsPerSecond = 1000000000;
constexpr int64_t kMaxTime = (int64_t{std::numeric_limits<int32_t>::max()} + 1) *
    kNanosecondsPerSecond - 1;
constexpr double kJoinTolerance = 1e-6;

int64_t time_ns(const JointTrajectoryPoint & point) {
  const auto & time = point.time_from_start;
  if (time.sec < 0 || time.nanosec >= kNanosecondsPerSecond) {
    throw std::invalid_argument("Invalid time_from_start");
  }
  return time.sec * kNanosecondsPerSecond + time.nanosec;
}

void set_time(JointTrajectoryPoint & point, int64_t time) {
  if (time < 0 || time > kMaxTime) throw std::invalid_argument("time_from_start out of range");
  point.time_from_start.sec = time / kNanosecondsPerSecond;
  point.time_from_start.nanosec = time % kNanosecondsPerSecond;
}

template<class Range>
bool finite(const Range & values) {
  return std::all_of(values.begin(), values.end(), [](double value) { return std::isfinite(value); });
}

void validate_names(const std::vector<std::string> & names, const std::string & field) {
  const std::set<std::string> unique(names.begin(), names.end());
  if (unique.size() != names.size() || unique.count("")) {
    throw std::invalid_argument(field + " contains duplicate or empty names");
  }
}

void validate_path(const JointTrajectory & path) {
  const size_t width = path.joint_names.size();
  if (width == 0 || path.points.size() < 2) throw std::invalid_argument("Empty joint path");
  validate_names(path.joint_names, "joint_names");
  if (time_ns(path.points.front()) != 0) throw std::invalid_argument("First timestamp must be zero");
  int64_t previous = -1;
  for (const auto & point : path.points) {
    if (point.positions.size() != width || point.velocities.size() != width ||
        point.accelerations.size() != width) {
      throw std::invalid_argument("Joint path row length does not match joint_names");
    }
    if (!finite(point.positions) || !finite(point.velocities) || !finite(point.accelerations)) {
      throw std::invalid_argument("Joint path contains a nonfinite value");
    }
    const auto time = time_ns(point);
    if (time <= previous) throw std::invalid_argument("time_from_start must be strictly increasing");
    previous = time;
  }
}

bool at_rest(const JointTrajectoryPoint & point, double tolerance) {
  const auto zero = [tolerance](double value) { return std::abs(value) <= tolerance; };
  return std::all_of(point.velocities.begin(), point.velocities.end(), zero) &&
      std::all_of(point.accelerations.begin(), point.accelerations.end(), zero);
}

void validate_fixed(const PourFixedTrajectory & fixed) {
  const auto & path = fixed.trajectory;
  validate_path(path);
  if (fixed.frame.empty() || fixed.generated.empty() ||
      (fixed.tilt_kind != "high" && fixed.tilt_kind != "low") ||
      !std::isfinite(fixed.end_angle_deg) || !finite(fixed.basket)) {
    throw std::invalid_argument("Invalid fixed trajectory metadata");
  }
  if (fixed.start.size() != path.joint_names.size()) {
    throw std::invalid_argument("start length does not match joint_names");
  }
  for (size_t j = 0; j < path.joint_names.size(); ++j) {
    const auto value = fixed.start.find(path.joint_names[j]);
    if (value == fixed.start.end() || !std::isfinite(value->second) ||
        path.points.front().positions[j] != value->second) {
      throw std::invalid_argument("First point differs from start for " + path.joint_names[j]);
    }
  }
  const double duration = static_cast<double>(time_ns(path.points.back())) / kNanosecondsPerSecond;
  if (fixed.segment_names.empty() || fixed.segment_names.size() != fixed.segment_end_times.size()) {
    throw std::invalid_argument("segment_names and segment_end_times length mismatch");
  }
  validate_names(fixed.segment_names, "segment_names");
  double previous = 0;
  for (const auto end : fixed.segment_end_times) {
    if (!std::isfinite(end) || end <= previous) {
      throw std::invalid_argument("segment_end_times must be finite and strictly increasing");
    }
    previous = end;
  }
  if (std::abs(previous - duration) > 1e-9) {
    throw std::invalid_argument("Last segment end does not match trajectory duration");
  }
  if (!std::isfinite(fixed.hold_start) || !std::isfinite(fixed.hold_end) ||
      !(0 < fixed.hold_start && fixed.hold_start < fixed.hold_end && fixed.hold_end < duration)) {
    throw std::invalid_argument("Invalid hold times");
  }
  const auto at_time = [](const JointTrajectoryPoint & point, double seconds) {
    return std::abs(static_cast<double>(time_ns(point)) / kNanosecondsPerSecond - seconds) <= .5e-9;
  };
  const auto hold = std::find_if(path.points.begin(), path.points.end() - 1, [&](const auto & point) {
    return at_time(point, fixed.hold_start);
  });
  if (hold == path.points.end() - 1 || !at_time(*std::next(hold), fixed.hold_end) ||
      hold->positions != std::next(hold)->positions || !at_rest(*hold, 0) ||
      !at_rest(*std::next(hold), 0)) {
    throw std::invalid_argument("Hold must be one stationary interval between two trajectory points");
  }
}

void write_yaml_string(std::ostream & out, const std::string & value) {
  constexpr char hex[] = "0123456789abcdef";
  out << '"';
  for (const unsigned char c : value) {
    if (c == '"' || c == '\\') out << '\\';
    if (c < 32 || c == 127) {
      out << "\\x" << hex[c >> 4] << hex[c & 15];
    } else {
      out << c;
    }
  }
  out << '"';
}

void write_yaml_double(std::ostream & out, double value) {
  if (!std::isfinite(value)) throw std::invalid_argument("Cannot serialize a nonfinite parameter");
  char buffer[64];
  const auto result = std::to_chars(buffer, buffer + sizeof(buffer), value);
  if (result.ec != std::errc{}) throw std::runtime_error("Cannot format a double parameter");
  const std::string text(buffer, result.ptr);
  out << text;
  if (text.find_first_of(".eE") == std::string::npos) out << ".0";
}

template<class Range, class Write>
void write_yaml_array(std::ostream & out, const Range & values, Write write, bool wrap) {
  out << '[';
  for (size_t index = 0; index < values.size(); ++index) {
    if (index != 0) out << (wrap && index % 8 == 0 ? ",\n      " : ", ");
    write(out, values[index]);
  }
  out << ']';
}

void write_yaml_value(std::ostream & out, const rclcpp::Parameter & parameter, bool wrap = false) {
  const auto integer = [](std::ostream & stream, int64_t value) { stream << value; };
  const auto boolean = [](std::ostream & stream, bool value) { stream << (value ? "true" : "false"); };
  switch (parameter.get_type()) {
    case rclcpp::PARAMETER_BOOL: boolean(out, parameter.as_bool()); break;
    case rclcpp::PARAMETER_INTEGER: integer(out, parameter.as_int()); break;
    case rclcpp::PARAMETER_DOUBLE: write_yaml_double(out, parameter.as_double()); break;
    case rclcpp::PARAMETER_STRING: write_yaml_string(out, parameter.as_string()); break;
    case rclcpp::PARAMETER_BOOL_ARRAY:
      write_yaml_array(out, parameter.as_bool_array(), boolean, wrap); break;
    case rclcpp::PARAMETER_INTEGER_ARRAY:
      write_yaml_array(out, parameter.as_integer_array(), integer, wrap); break;
    case rclcpp::PARAMETER_DOUBLE_ARRAY:
      write_yaml_array(out, parameter.as_double_array(), write_yaml_double, wrap); break;
    case rclcpp::PARAMETER_STRING_ARRAY:
      write_yaml_array(out, parameter.as_string_array(), write_yaml_string, wrap); break;
    default: throw std::invalid_argument("Unsupported parameter type for " + parameter.get_name());
  }
}

JointTrajectory widen(const JointTrajectory & source, const std::vector<std::string> & names,
    const std::map<std::string, double> & start) {
  validate_path(source);
  for (const auto & name : source.joint_names) {
    if (std::find(names.begin(), names.end(), name) == names.end()) {
      throw std::invalid_argument("Path moves a joint outside the coordinated group: " + name);
    }
  }
  JointTrajectory wide;
  wide.joint_names = names;
  wide.points.resize(source.points.size());
  for (const auto & name : names) {
    const auto value = start.find(name);
    if (value == start.end() || !std::isfinite(value->second)) {
      throw std::invalid_argument("Missing finite start position for " + name);
    }
    const auto joint = std::find(source.joint_names.begin(), source.joint_names.end(), name);
    const size_t column = joint - source.joint_names.begin();
    const bool present = joint != source.joint_names.end();
    for (size_t i = 0; i < source.points.size(); ++i) {
      const auto & point = source.points[i];
      auto & row = wide.points[i];
      row.time_from_start = point.time_from_start;
      row.positions.push_back(present ? point.positions[column] : value->second);
      row.velocities.push_back(present ? point.velocities[column] : 0.0);
      row.accelerations.push_back(present ? point.accelerations[column] : 0.0);
    }
  }
  return wide;
}
} // namespace

geometry_msgs::msg::Pose return_via_pose(const geometry_msgs::msg::Pose & rise,
    const geometry_msgs::msg::Pose & home, double fraction, double raise, double untilt) {
  if (!std::isfinite(fraction) || fraction < 0 || fraction > 1 ||
      !std::isfinite(untilt) || untilt < 0 || untilt > 1 ||
      !std::isfinite(raise) || raise < 0 || raise > .2) {
    throw std::invalid_argument("Return via fraction and untilt must be in [0, 1], raise in [0, 0.2] m");
  }
  const Eigen::Vector3d from(rise.position.x, rise.position.y, rise.position.z);
  const Eigen::Vector3d to(home.position.x, home.position.y, home.position.z);
  const Eigen::Vector3d position = (1 - fraction) * from + fraction * to + Eigen::Vector3d(0, 0, raise);
  if (!from.allFinite() || !to.allFinite() || !position.allFinite()) {
    throw std::invalid_argument("Return via positions must be finite");
  }
  const auto normalized = [](const geometry_msgs::msg::Quaternion & msg) {
    Eigen::Quaterniond q(msg.w, msg.x, msg.y, msg.z);
    if (!q.coeffs().allFinite()) throw std::invalid_argument("Return via orientation must be finite");
    const double scale = q.coeffs().cwiseAbs().maxCoeff();
    if (scale == 0) throw std::invalid_argument("Return via orientation must have a nonzero quaternion");
    q.coeffs() /= scale;
    q.normalize();
    return q;
  };
  const auto start = normalized(rise.orientation);
  auto end = normalized(home.orientation);
  if (start.dot(end) < 0) end.coeffs() *= -1;
  const auto orientation = start.slerp(untilt, end).normalized();
  geometry_msgs::msg::Pose via;
  via.position.x = position.x();
  via.position.y = position.y();
  via.position.z = position.z();
  via.orientation.x = orientation.x();
  via.orientation.y = orientation.y();
  via.orientation.z = orientation.z();
  via.orientation.w = orientation.w();
  return via;
}

std::vector<rclcpp::Parameter> PourFixedTrajectory::to_parameters(const std::string & prefix) const {
  validate_fixed(*this);
  std::vector<rclcpp::Parameter> parameters;
  const auto add = [&](const std::string & field, const auto & value) {
    parameters.emplace_back(prefix + "." + field, value);
  };
  add("end_angle_deg", end_angle_deg);
  add("tilt_kind", tilt_kind);
  add("frame", frame);
  add("basket", std::vector<double>(basket.begin(), basket.end()));
  add("generated", generated);
  add("joint_names", trajectory.joint_names);
  std::vector<double> start_positions;
  for (const auto & joint : trajectory.joint_names) start_positions.push_back(start.at(joint));
  add("start", start_positions);
  add("point_count", static_cast<int64_t>(trajectory.points.size()));
  std::vector<int64_t> times;
  std::vector<double> positions, velocities, accelerations;
  for (const auto & point : trajectory.points) {
    times.push_back(time_ns(point));
    positions.insert(positions.end(), point.positions.begin(), point.positions.end());
    velocities.insert(velocities.end(), point.velocities.begin(), point.velocities.end());
    accelerations.insert(accelerations.end(), point.accelerations.begin(), point.accelerations.end());
  }
  add("time_from_start_ns", times);
  add("positions", positions);
  add("velocities", velocities);
  add("accelerations", accelerations);
  add("segment_names", segment_names);
  add("segment_end_times", segment_end_times);
  add("hold_start", hold_start);
  add("hold_end", hold_end);
  if (!settings.empty()) {
    std::vector<std::string> names, values;
    for (const auto & [name, value] : settings) {
      names.push_back(name);
      values.push_back(value);
    }
    add("settings_names", names);
    add("settings_values", values);
  }
  if (!generator.empty()) add("generator", generator);
  return parameters;
}

std::optional<PourFixedTrajectory> PourFixedTrajectory::from_parameters(
    const std::vector<rclcpp::Parameter> & parameters, std::string & reason, const std::string & prefix) {
  std::string field;
  try {
    const std::string base = prefix + ".";
    std::map<std::string, const rclcpp::Parameter *> fields;
    for (const auto & parameter : parameters) {
      const auto & name = parameter.get_name();
      if (name.rfind(base, 0) == 0 && !fields.emplace(name.substr(base.size()), &parameter).second) {
        throw std::invalid_argument("Duplicate parameter " + name);
      }
    }
    const auto read = [&](const std::string & key) -> const rclcpp::Parameter & {
      field = key;
      const auto found = fields.find(key);
      if (found == fields.end()) throw std::invalid_argument("Missing parameter");
      return *found->second;
    };
    PourFixedTrajectory fixed;
    fixed.end_angle_deg = read("end_angle_deg").as_double();
    fixed.tilt_kind = read("tilt_kind").as_string();
    fixed.frame = read("frame").as_string();
    const auto & basket = read("basket").as_double_array();
    if (basket.size() != fixed.basket.size()) throw std::invalid_argument("Expected x, y, z and yaw");
    std::copy(basket.begin(), basket.end(), fixed.basket.begin());
    fixed.generated = read("generated").as_string();
    auto & path = fixed.trajectory;
    path.joint_names = read("joint_names").as_string_array();
    const auto width = path.joint_names.size();
    const auto & start = read("start").as_double_array();
    if (width == 0 || start.size() != width) throw std::invalid_argument("Length mismatch with joint_names");
    for (size_t j = 0; j < width; ++j) fixed.start.emplace(path.joint_names[j], start[j]);
    const auto rows = read("point_count").as_int();
    const auto & times = read("time_from_start_ns").as_integer_array();
    if (rows < 2 || static_cast<uint64_t>(rows) != times.size() ||
        times.size() > std::numeric_limits<size_t>::max() / width) {
      throw std::invalid_argument("Length mismatch with point_count");
    }
    const auto flat = [&](const std::string & key) -> const std::vector<double> & {
      const auto & values = read(key).as_double_array();
      if (values.size() != times.size() * width) throw std::invalid_argument("Flattened length mismatch");
      return values;
    };
    const auto & positions = flat("positions");
    const auto & velocities = flat("velocities");
    const auto & accelerations = flat("accelerations");
    field = "time_from_start_ns";
    path.points.resize(times.size());
    for (size_t i = 0; i < times.size(); ++i) {
      const size_t offset = i * width;
      auto & point = path.points[i];
      set_time(point, times[i]);
      point.positions.assign(positions.begin() + offset, positions.begin() + offset + width);
      point.velocities.assign(velocities.begin() + offset, velocities.begin() + offset + width);
      point.accelerations.assign(accelerations.begin() + offset, accelerations.begin() + offset + width);
    }
    fixed.segment_names = read("segment_names").as_string_array();
    fixed.segment_end_times = read("segment_end_times").as_double_array();
    fixed.hold_start = read("hold_start").as_double();
    fixed.hold_end = read("hold_end").as_double();
    if (fields.count("settings_names") || fields.count("settings_values")) {
      const auto & names = read("settings_names").as_string_array();
      validate_names(names, "settings_names");
      const auto & values = read("settings_values").as_string_array();
      if (names.size() != values.size()) throw std::invalid_argument("Length mismatch with settings_names");
      for (size_t i = 0; i < names.size(); ++i) fixed.settings.emplace(names[i], values[i]);
    }
    if (fields.count("generator")) fixed.generator = read("generator").as_string_array();
    field.clear();
    validate_fixed(fixed);
    reason.clear();
    return fixed;
  } catch (const std::exception & error) {
    reason = (field.empty() ? "" : prefix + "." + field + ": ") + error.what();
    return std::nullopt;
  }
}

void scale_time(JointTrajectory & trajectory, double scale) {
  if (!std::isfinite(scale) || scale <= 0 || scale > 1) {
    throw std::invalid_argument("pour_fixed.speed_scale must be in (0, 1]");
  }
  validate_path(trajectory);
  if (scale == 1) return;
  std::vector<int64_t> times;
  times.reserve(trajectory.points.size());
  for (const auto & point : trajectory.points) {
    const long double scaled = static_cast<long double>(time_ns(point)) / scale;
    if (scaled > kMaxTime) throw std::invalid_argument("Scaled stored trajectory exceeds duration range");
    const auto time = std::llround(scaled);
    if (time > kMaxTime || (!times.empty() && time <= times.back())) {
      throw std::invalid_argument("Scaled stored trajectory cannot preserve its timestamps");
    }
    times.push_back(time);
  }
  for (size_t i = 0; i < trajectory.points.size(); ++i) {
    auto & point = trajectory.points[i];
    set_time(point, times[i]);
    for (auto & velocity : point.velocities) velocity *= scale;
    for (auto & acceleration : point.accelerations) acceleration *= scale * scale;
  }
}

void replace_constant_joints(JointTrajectory & trajectory, const std::map<std::string, double> & measured,
    const std::vector<std::string> & right_joints) {
  validate_path(trajectory);
  const auto & names = trajectory.joint_names;
  for (const auto & joint : right_joints) {
    if (std::find(names.begin(), names.end(), joint) == names.end()) {
      throw std::invalid_argument("Stored trajectory is missing right-arm joint " + joint);
    }
  }
  std::vector<std::pair<size_t, double>> replacements;
  for (size_t j = 0; j < names.size(); ++j) {
    const auto position = measured.find(names[j]);
    if (position == measured.end() || !std::isfinite(position->second)) {
      throw std::invalid_argument("Missing finite measured position for " + names[j]);
    }
    const auto range = std::minmax_element(trajectory.points.begin(), trajectory.points.end(),
        [j](const auto & a, const auto & b) { return a.positions[j] < b.positions[j]; });
    if (range.second->positions[j] - range.first->positions[j] > 1e-9) continue;
    if (std::find(right_joints.begin(), right_joints.end(), names[j]) != right_joints.end()) {
      throw std::invalid_argument("Stored trajectory has constant right-arm joint " + names[j]);
    }
    replacements.emplace_back(j, position->second);
  }
  for (auto & point : trajectory.points) {
    for (const auto & [column, position] : replacements) {
      point.positions[column] = position;
      point.velocities[column] = point.accelerations[column] = 0;
    }
  }
}

bool pour_setting(const std::string & name) {
  static const std::set<std::string> keys = {"smooth_motion", "path_simplification_tolerance",
      "trajectory_sample_period", "continuous_start_tolerance", "collision_check_step",
      "planning_frame", "planning_pipeline", "planning_time", "ompl_planning_attempts",
      "pose_position_tolerance", "pose_orientation_tolerance", "coordinated_group",
      "approach.cup_height", "arms.left.group", "arms.left.joints", "arms.left.tcp",
      "arms.left.gripper_joint", "arms.right.group", "arms.right.joints", "arms.right.tcp",
      "arms.right.gripper_joint", "speeds.override"};
  // Removed round-trip settings: older files still store them, but they never shaped the sweep.
  static const std::set<std::string> removed = {"pour.sweep_enabled", "pour.design_angle_deg",
      "pour.shift", "pour.clearance", "pour.hold_duration",
      "speeds.pour.round_trip_lower_raise.velocity",
      "speeds.pour.round_trip_lower_raise.acceleration"};
  if (removed.count(name)) return false;
  if (name.rfind("pour.", 0) == 0) return true;
  return name.rfind("speeds.pour.", 0) == 0 ||
         name.rfind("robot_description_planning.joint_limits.", 0) == 0 || keys.count(name);
}

std::string settings_mismatch(const std::map<std::string, std::string> & stored,
    const std::map<std::string, std::string> & live) {
  size_t mismatches = 0;
  std::ostringstream reason;
  for (const auto & [name, expected] : stored) {
    if (!pour_setting(name)) continue; // Older files also stored unrelated settings.
    const auto current = live.find(name);
    if (current != live.end() && current->second == expected) continue;
    if (++mismatches <= 3) {
      reason << (mismatches == 1 ? "Settings mismatch: " : ", ") << name << " (stored=" << expected
             << ", live=" << (current == live.end() ? "<missing>" : current->second) << ')';
    }
  }
  if (mismatches > 1) reason << " (" << mismatches << " mismatches total)";
  return reason.str();
}

std::map<std::string, std::string> settings_snapshot(
    const std::vector<rclcpp::Parameter> & parameters) {
  std::map<std::string, std::string> settings;
  for (const auto & parameter : parameters) {
    const auto & name = parameter.get_name();
    if (!pour_setting(name)) continue;
    std::ostringstream value;
    value.imbue(std::locale::classic());
    write_yaml_value(value, parameter);
    settings.emplace(name, value.str());
  }
  return settings;
}

JointTrajectory assemble_pour_fixed_path(const JointTrajectory & front, const JointTrajectory & back,
    const std::vector<std::string> & names, const std::map<std::string, double> & start,
    double hold_duration) {
  validate_names(names, "coordinated group");
  if (!std::isfinite(hold_duration) || hold_duration < 1e-9 ||
      hold_duration >= static_cast<double>(kMaxTime) / kNanosecondsPerSecond) {
    throw std::invalid_argument("Invalid stationary hold duration");
  }
  auto joined = widen(front, names, start);
  auto tail = widen(back, names, start);
  const auto & end = joined.points.back();
  const auto & restart = tail.points.front();
  if (!at_rest(end, kJoinTolerance) || !at_rest(restart, kJoinTolerance)) {
    throw std::invalid_argument("Hold seam must have zero velocity and acceleration");
  }
  auto & first = joined.points.front();
  for (size_t j = 0; j < names.size(); ++j) {
    if (std::abs(end.positions[j] - restart.positions[j]) > kJoinTolerance) {
      throw std::invalid_argument("Hold seam position mismatch for " + names[j]);
    }
    if (std::abs(first.positions[j] - start.at(names[j])) > kJoinTolerance) {
      throw std::invalid_argument("First point differs from start for " + names[j]);
    }
    first.positions[j] = start.at(names[j]);
  }
  std::fill(joined.points.back().velocities.begin(), joined.points.back().velocities.end(), 0.0);
  std::fill(joined.points.back().accelerations.begin(), joined.points.back().accelerations.end(), 0.0);
  auto hold = joined.points.back();
  const int64_t offset = time_ns(hold) + std::llround(hold_duration * kNanosecondsPerSecond);
  set_time(hold, offset);
  joined.points.push_back(std::move(hold));
  for (size_t i = 1; i < tail.points.size(); ++i) {
    auto & point = tail.points[i];
    set_time(point, offset + time_ns(point));
    joined.points.push_back(std::move(point));
  }
  return joined;
}
} // namespace demo_1f
