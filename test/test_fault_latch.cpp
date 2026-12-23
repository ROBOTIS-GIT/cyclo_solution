#include "demo_1f/tasks/fault_latch.hpp"
#include <gtest/gtest.h>

// Phase 4d-1: the fault latch alone, without a node.
namespace demo_1f {
TEST(FaultLatchTest, TheFirstFaultStaysTheCodeAndLaterCausesAreAppendedOnce) {
  FaultLatch fault(rclcpp::get_logger("fault_latch_test"));
  EXPECT_FALSE(fault.latched());
  fault.latch("SCENE_UNCONFIRMED", "scene");
  EXPECT_TRUE(fault.latched());
  EXPECT_EQ(fault.code(), "SCENE_UNCONFIRMED");
  EXPECT_EQ(fault.detail(), "scene");
  fault.latch("STOP_UNCONFIRMED", "arm");
  fault.latch("SCENE_UNCONFIRMED", "scene"); // Repeated every tick: recorded once.
  fault.latch("STOP_UNCONFIRMED", "arm");
  EXPECT_EQ(fault.code(), "SCENE_UNCONFIRMED");
  EXPECT_EQ(fault.detail(), "scene; then STOP_UNCONFIRMED: arm");
}
} // namespace demo_1f
