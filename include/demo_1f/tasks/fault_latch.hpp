#pragma once
#include <rclcpp/logger.hpp>
#include <string>
#include <vector>

namespace demo_1f {
// The task layer's fault: set once, never cleared in this process. The demo, the standalone
// actions, the head and the side slot start nothing new while it is latched.
class FaultLatch {
public:
  explicit FaultLatch(rclcpp::Logger logger) : logger_(logger) {}
  void latch(const std::string & code, const std::string & detail);
  bool latched() const { return latched_; }
  // The first fault's code; later causes are appended to the detail only.
  const std::string & code() const { return code_; }
  const std::string & detail() const { return detail_; }

private:
  rclcpp::Logger logger_;
  bool latched_{false};
  std::string code_, detail_;
  std::vector<std::string> causes_; // "CODE: detail" of every latched cause, in order.
};
} // namespace demo_1f
