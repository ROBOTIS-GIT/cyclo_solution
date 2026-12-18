#pragma once
#include <rclcpp/rclcpp.hpp>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace demo_1f {
// Factor applied to each menu's validate() speed caps; keep at or above speeds.override.
constexpr double kMenuCapOverride = 1.8;

struct MotionScale {
  double velocity{};
  double acceleration{};
};

// Declares raw parameters once. Consumers use the effective scales returned by resolve().
class SpeedConfig {
public:
  explicit SpeedConfig(rclcpp::Node & node);
  MotionScale resolve(const std::string & step) const;
  // speeds.* entries never resolved and not a defined (inactive) motion_sequences step: likely typos.
  std::vector<std::string> unused(rclcpp::Node & node) const;

private:
  std::map<std::string, double> scales_;
  mutable std::set<std::string> resolved_;
};
} // namespace demo_1f
