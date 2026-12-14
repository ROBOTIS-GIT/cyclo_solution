#include "demo_1f/motions/common/cup_config.hpp"
#include "demo_1f/motions/pick/pick_geometry.hpp"
#include "demo_1f/motions/pour/pour_geometry.hpp"
#include "demo_1f/runtime/config.hpp"
#include <algorithm>
#include <gtest/gtest.h>
#include <limits>
#include <map>
#include <stdexcept>

namespace demo_1f {
namespace {
// Effective scales from the old motion YAMLs and C++ defaults, recorded before migration.
const std::map<std::string, MotionScale> sequence_baseline = {
    {"left_to_right.face_each_other", {0.4, 0.4}},
    {"left_to_right.open_approach", {0.4, 0.4}},
    {"left_to_right.receiver_close", {1.0, 1.0}},
    {"left_to_right.giver_release", {1.0, 1.0}},
    {"left_to_right.retreat_together", {0.4, 0.4}},
    {"right_to_left.face_each_other", {0.56, 0.56}},
    {"right_to_left.open_approach", {0.56, 0.56}},
    {"right_to_left.receiver_close", {1.0, 1.0}},
    {"right_to_left.giver_release", {1.0, 1.0}},
    {"right_to_left.retreat_together", {0.56, 0.56}},
    {"right_return.giver_home_via", {0.49, 0.49}},
    {"right_return.giver_home", {0.49, 0.49}},
    {"handover_right_return.right_retreat", {0.56, 0.56}},
    {"handover_right_return.giver_home_via", {0.49, 0.49}},
    {"handover_right_return.giver_home", {0.49, 0.49}},
    {"handover_left_retreat.left_retreat", {0.28, 0.28}},
    {"cup_right_return.giver_home", {0.35, 0.35}},
    {"cup_back_right_return.cup_exit", {0.28, 0.28}},
    {"cup_back_right_return.cup_clear", {0.28, 0.28}},
    {"cup_back_right_return.giver_home", {0.35, 0.35}},
    {"left_return.left_home_via", {0.35, 0.35}},
    {"left_return.left_home", {0.35, 0.35}},
    {"left_recover_via.left_home_via", {0.35, 0.35}}, // Cup recovery (2026-12-08).
    {"place_left_return.left_lift_via", {0.35, 0.35}},
    {"place_left_return.left_home", {0.35, 0.35}},
    {"cup_left_to_right.cup_ready", {0.56, 0.56}},
    {"cup_left_to_right_continuous.cup_insert_joint", {0.28, 0.28}},
    {"cup_left_to_right_grasp.cup_insert", {0.11, 0.03}},
    {"cup_left_to_right_grasp.receiver_close", {1.0, 1.0}},
    {"cup_left_to_right_release.giver_release", {1.0, 1.0}},
    {"cup_left_to_right_release.cup_retreat", {0.21, 0.14}},
    {"cup_right_to_left.receiver_open", {1.0, 1.0}},
    {"cup_right_to_left_grasp.cup_insert", {0.14, 0.07}},
    {"cup_right_to_left_grasp.receiver_close", {1.0, 1.0}},
    {"cup_right_to_left_release.giver_release", {1.0, 1.0}},
    {"cup_right_to_left_release.cup_retreat", {0.21, 0.14}},
    {"cup_right_to_left_release.giver_via", {0.42, 0.42}},
    {"cup_right_to_left_release.giver_home", {0.42, 0.42}},
    {"initial_pose.open_left", {0.15, 0.15}},
    {"initial_pose.open_right", {0.15, 0.15}},
    {"initial_pose.observe_robot", {0.35, 0.35}},
    {"look_right.turn_head", {0.3, 0.3}},
    {"look_left.turn_head", {0.3, 0.3}},
    {"look_middle.turn_head", {0.3, 0.3}},
};

void expect_scale(MotionScale actual, MotionScale baseline, double multiplier) {
  EXPECT_EQ(actual.velocity, std::min(1.0, baseline.velocity * multiplier));
  EXPECT_EQ(actual.acceleration, std::min(1.0, baseline.acceleration * multiplier));
}

void check_demo_scales(double multiplier) {
  rclcpp::NodeOptions options;
  options.use_global_arguments(false).arguments({"--ros-args",
      "--params-file", DEMO_CONFIG_DIR "/handover.yaml",
      "--params-file", DEMO_CONFIG_DIR "/demo.yaml",
      "--params-file", DEMO_CONFIG_DIR "/approach.yaml",
      "--params-file", DEMO_CONFIG_DIR "/pick.yaml",
      "--params-file", DEMO_CONFIG_DIR "/speeds.yaml"});
  // Baselines are per-step values; the deployed override (1.8) is tested separately.
  options.parameter_overrides({rclcpp::Parameter("speeds.override", multiplier)});
  rclcpp::Node node("handover_demo", options);
  const SpeedConfig speeds(node);
  const auto config = load_config(node, speeds);
  const auto approach = load_approach_config(node, speeds);
  const auto pick = load_pick_config(node, speeds);
  const auto pour = load_pour_config(node, speeds);
  EXPECT_DOUBLE_EQ(node.get_parameter("speeds.override").as_double(), multiplier);
  EXPECT_TRUE(node.describe_parameter("speeds.override").read_only);
  EXPECT_TRUE(speeds.unused(node).empty());

  expect_scale({config.velocity_scale, config.acceleration_scale}, {.15, .15}, multiplier);
  size_t steps = 0;
  for (const auto & [seq, sequence] : config.motion_sequences) {
    ASSERT_TRUE(sequence.validation_error.empty()) << seq << ": " << sequence.validation_error;
    for (const auto & step : sequence.steps) {
      ++steps;
      const auto name = seq + "." + step.name;
      SCOPED_TRACE(name);
      const auto baseline = sequence_baseline.find(name);
      ASSERT_NE(baseline, sequence_baseline.end());
      expect_scale({step.velocity_scale, step.acceleration_scale}, baseline->second, multiplier);
    }
  }
  EXPECT_EQ(steps, sequence_baseline.size());
  EXPECT_TRUE(left_joint_sequence_error(config, "left_recover_via").empty()); // Startup check.

  expect_scale({approach.travel_scale, approach.travel_acceleration}, {.4, .4}, multiplier);
  expect_scale({approach.refine_speed, approach.refine_acceleration}, {.06, .015}, multiplier);
  expect_scale({approach.refine_correction_speed, approach.refine_correction_acceleration},
      {.20, .12}, multiplier);
  expect_scale({approach.gripper_scale, approach.gripper_acceleration}, {1.0, 1.0}, multiplier);
  expect_scale(approach.view_line, {.20, .10}, multiplier);
  expect_scale(approach.view_travel, {.35, .25}, multiplier);
  expect_scale({pick.speed, pick.acceleration}, {.35, .7}, multiplier);
  expect_scale({pick.insert_speed, pick.insert_acceleration}, {.14, .07}, multiplier);
  expect_scale({pick.lift_speed, pick.lift_acceleration}, {.42, .56}, multiplier);
  expect_scale(pick.place_carry, {.3, .3}, multiplier);
  expect_scale(pick.place_linear, {.14, .035}, multiplier);
  expect_scale({pour.ptp_speed, pour.ptp_acceleration}, {.4, .4}, multiplier);
  expect_scale(pour.return_scale, {.4, .4}, multiplier);
  expect_scale({pour.tilt_speed, pour.tilt_acceleration}, {.5, .25}, multiplier);
  expect_scale({pour.sweep_speed, pour.sweep_acceleration}, {.3, .15}, multiplier);
  expect_scale({pour.sweep_tilt_speed, pour.sweep_tilt_acceleration}, {1.0, .5}, multiplier);
}

TEST(DemoSpeeds, DefaultOverrideMatchesEveryPreviousScale) {
  check_demo_scales(1.0);
}

TEST(DemoSpeeds, HalfOverrideHalvesEveryPreviousScale) {
  check_demo_scales(.5);
}

TEST(DemoSpeeds, DeployedOverridePassesEveryMenuCap) {
  check_demo_scales(1.8); // Menu validate() caps = pre-override caps x1.8 (2026-12-01).
}

TEST(DemoSpeeds, CapsTheProductAndInheritsAnOmittedSequenceAxis) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      rclcpp::Parameter("speeds.override", 2.0),
      rclcpp::Parameter("speeds.default.velocity", .15),
      rclcpp::Parameter("speeds.default.acceleration", .2),
      rclcpp::Parameter("speeds.sequences.initial_pose.observe_robot.velocity", .8),
  });
  rclcpp::Node node("test_speed_clamp", options);
  const SpeedConfig speeds(node);
  expect_scale(speeds.resolve("sequences.initial_pose.observe_robot"), {1.0, .4}, 1.0);
  expect_scale(speeds.resolve("sequences.initial_pose.open_left"), {.3, .4}, 1.0);
  EXPECT_TRUE(node.describe_parameter("speeds.sequences.initial_pose.observe_robot.velocity").read_only);
  EXPECT_DOUBLE_EQ(node.get_parameter("speeds.sequences.initial_pose.observe_robot.velocity").as_double(), .8);
  EXPECT_THROW(speeds.resolve("pour.above"), std::invalid_argument);
}

TEST(DemoSpeeds, ReportsEntriesThatMatchNoStep) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      rclcpp::Parameter("speeds.override", 1.0),
      rclcpp::Parameter("speeds.default.velocity", .15),
      rclcpp::Parameter("speeds.default.acceleration", .15),
      rclcpp::Parameter("speeds.sequences.demo.used.velocity", .3),
      rclcpp::Parameter("speeds.sequences.demo.inactive.velocity", .3),
      rclcpp::Parameter("speeds.sequences.demo.typo_step.velocity", .3),
      rclcpp::Parameter("speeds.pour.typo.velocity", .3),
      rclcpp::Parameter("motion_sequences.demo.inactive.type", "joint"),
  });
  rclcpp::Node node("test_speed_unused", options);
  const SpeedConfig speeds(node);
  speeds.resolve("default");
  speeds.resolve("sequences.demo.used");
  EXPECT_EQ(speeds.unused(node),
      (std::vector<std::string>{"speeds.pour.typo", "speeds.sequences.demo.typo_step"}));
}

TEST(DemoSpeeds, RejectsLegacyAndInvalidParametersAtStartup) {
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("speeds.override", 1.0),
        rclcpp::Parameter("speeds.pour.above.velocity", 1.2)});
    rclcpp::Node node("test_speed_above_one", options);
    EXPECT_THROW(SpeedConfig{node}, std::invalid_argument);
  }
  for (const std::string key : {"velocity_scale", "motion_sequences.initial_pose.open_left.acceleration_scale",
           "pick.insert_speed", "approach.gripper_scale", "pour.sweep_speed"}) {
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("speeds.override", 1.0), rclcpp::Parameter(key, .2)});
    rclcpp::Node node("test_legacy_speed", options);
    EXPECT_THROW(SpeedConfig{node}, std::invalid_argument) << key;
  }
  for (const auto value : {0.0, -0.1, std::numeric_limits<double>::infinity(),
           std::numeric_limits<double>::quiet_NaN()}) {
    for (const std::string key : {"speeds.override", "speeds.default.velocity"}) {
      rclcpp::NodeOptions options;
      options.parameter_overrides({rclcpp::Parameter("speeds.override", 1.0), rclcpp::Parameter(key, value)});
      rclcpp::Node node("test_invalid_speed", options);
      EXPECT_THROW(SpeedConfig{node}, std::invalid_argument) << key;
    }
  }
}
} // namespace
} // namespace demo_1f
