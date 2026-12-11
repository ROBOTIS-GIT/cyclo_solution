#pragma once
#include "demo_1f/motions/common/cup_config.hpp"
#include "demo_1f/runtime/state/robot_context.hpp"
#include <optional>

namespace demo_1f {
// Reads the head track captured continuously by RobotContext, including temporary occlusion.
// after: only an estimate whose newest image was taken after that time.
class HeadCupObserver {
public:
  HeadCupObserver(RobotContext & context, const ApproachConfig & config)
      : context_(context), config_(config) {}

  bool poll(const std::string & cup_id,
      geometry_msgs::msg::PoseStamped & estimate,
      double & position_error,
      std::string & reason,
      std::optional<TimePoint> after = std::nullopt) const;
  // Newest single frame of kCupSource taken after `after`, same checks; no 3-sample track.
  // position_error, when given, receives the frame's BODY uncertainty.
  bool poll_frame(const std::string & cup_id,
      geometry_msgs::msg::PoseStamped & estimate,
      std::string & reason,
      TimePoint after,
      double * position_error = nullptr) const;

private:
  bool valid_sample(CupState & state,
      const std::string & cup_id,
      std::string & reason) const;
  bool check(const CupState & state, std::string & reason) const;
  static void fill(const CupState & state, geometry_msgs::msg::PoseStamped & estimate);
  RobotContext & context_;
  const ApproachConfig & config_;
};
} // namespace demo_1f
