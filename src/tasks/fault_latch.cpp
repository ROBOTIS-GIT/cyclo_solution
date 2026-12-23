#include "demo_1f/tasks/fault_latch.hpp"
#include <algorithm>
#include <rclcpp/logging.hpp>

namespace demo_1f {
void FaultLatch::latch(const std::string & code, const std::string & detail) {
  const auto cause = code + ": " + detail;
  const bool known = std::find(causes_.begin(), causes_.end(), cause) != causes_.end();
  if (!known) causes_.push_back(cause);
  if (!latched_) {
    code_ = code;
    detail_ = detail;
    RCLCPP_ERROR(logger_, "Fault latched: %s", cause.c_str());
  } else if (!known) {
    // The first cause stays the reported code; a later one (an unconfirmed stop) is appended.
    detail_ += "; then " + cause;
    RCLCPP_ERROR(logger_, "Further fault while %s is latched: %s", code_.c_str(), cause.c_str());
  }
  latched_ = true;
}
} // namespace demo_1f
