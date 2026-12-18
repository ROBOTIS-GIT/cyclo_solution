#pragma once
#include "demo_1f/core/types.hpp"
#include "demo_1f/runtime/speeds.hpp"
#include <rclcpp/rclcpp.hpp>

namespace demo_1f {
Config load_config(rclcpp::Node & node, const SpeedConfig & speeds);
std::string validate_motion_sequence(const MotionSequence & sequence, const Config & config);
std::string handover_return_error(const Config & config, bool independent_return);
std::string cup_back_return_error(const Config & config, bool independent_return);
} // namespace demo_1f
