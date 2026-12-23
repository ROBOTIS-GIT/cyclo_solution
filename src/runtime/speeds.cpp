#include "demo_1f/runtime/speeds.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string_view>

namespace demo_1f {
namespace {
bool ends_with(std::string_view name, std::string_view suffix) {
  return name.size() >= suffix.size() && name.substr(name.size() - suffix.size()) == suffix;
}

bool legacy_speed(std::string_view name) {
  if (name == "velocity_scale" || name == "acceleration_scale") return true;
  if (name.rfind("motion_sequences.", 0) == 0) {
    return ends_with(name, ".velocity_scale") || ends_with(name, ".acceleration_scale");
  }
  for (const std::string_view key : {
           "pour.ptp_speed", "pour.lin_speed", "pour.tilt_speed", "pour.tilt_acceleration",
           "pour.sweep_speed", "pour.sweep_acceleration", "pour.sweep_tilt_speed",
           "pour.sweep_tilt_acceleration", "pick.speed", "pick.acceleration", "pick.insert_speed",
           "pick.insert_acceleration", "pick.lift_speed", "pick.lift_acceleration",
           "approach.travel_scale", "approach.refine_speed", "approach.refine_correction_speed",
           "approach.refine_correction_acceleration", "approach.gripper_scale"}) {
    if (name == key) return true;
  }
  return false;
}
} // namespace

SpeedConfig::SpeedConfig(rclcpp::Node & node) {
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  const auto & overrides = node.get_node_parameters_interface()->get_parameter_overrides();
  for (const auto & [name, value] : overrides) {
    if (legacy_speed(name)) {
      throw std::invalid_argument("Obsolete speed parameter " + name + "; use config/speeds.yaml");
    }
    if (name.rfind("speeds.", 0) != 0) continue;
    if (value.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
      throw std::invalid_argument(name + " must be a floating-point number");
    }
    const auto scale = node.declare_parameter<double>(name, value.get<double>(), descriptor);
    if (!std::isfinite(scale) || scale <= 0) {
      throw std::invalid_argument(name + " must be positive and finite");
    }
    if (name != "speeds.override" && scale > 1) {
      throw std::invalid_argument(name + " must be at most 1.0; scale all steps with speeds.override");
    }
    scales_.emplace(name, scale);
  }
  const auto multiplier = scales_.find("speeds.override");
  if (multiplier == scales_.end()) {
    throw std::invalid_argument("Missing speeds.override; load config/speeds.yaml");
  }
  const double override_scale = multiplier->second;
  scales_.erase(multiplier);
  for (auto & [name, scale] : scales_) {
    scale = std::min(1.0, scale * override_scale);
    if (scale <= 0) {
      throw std::invalid_argument(name + " underflows with speeds.override");
    }
  }
}

MotionScale SpeedConfig::resolve(const std::string & step) const {
  const auto component = [&](const char * axis) {
    const std::string key = "speeds." + step + "." + axis;
    auto scale = scales_.find(key);
    if (scale == scales_.end() && step.rfind("sequences.", 0) == 0) {
      scale = scales_.find(std::string("speeds.default.") + axis);
    }
    if (scale == scales_.end()) {
      throw std::invalid_argument("Missing " + key + "; load config/speeds.yaml");
    }
    resolved_.insert(scale->first);
    return scale->second;
  };
  return {component("velocity"), component("acceleration")};
}

std::vector<std::string> SpeedConfig::unused(rclcpp::Node & node) const {
  const auto & overrides = node.get_node_parameters_interface()->get_parameter_overrides();
  const std::string sequences = "speeds.sequences.";
  std::set<std::string> names;
  for (const auto & [name, scale] : scales_) {
    if (resolved_.count(name)) continue;
    const auto step = name.substr(0, name.rfind('.')); // Drop .velocity / .acceleration.
    if (step.rfind(sequences, 0) == 0) {
      // Defined but left out of the sequence order: kept for when it is enabled again.
      const auto defined = "motion_sequences." + step.substr(sequences.size()) + ".";
      const bool inactive = std::any_of(overrides.begin(), overrides.end(),
          [&](const auto & entry) { return entry.first.rfind(defined, 0) == 0; });
      if (inactive) continue;
    }
    names.insert(step);
  }
  return {names.begin(), names.end()};
}
} // namespace demo_1f
