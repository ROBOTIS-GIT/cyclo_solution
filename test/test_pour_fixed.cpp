#include "demo_1f/motions/pour/pour_fixed_trajectory.hpp"

#include "pour_mcap_writer.hpp"
#include <gtest/gtest.h>
#include <rosbag2_cpp/reader.hpp>
#include <rclcpp/parameter_map.hpp>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <stdexcept>

namespace demo_1f {
namespace {
using trajectory_msgs::msg::JointTrajectory;
using trajectory_msgs::msg::JointTrajectoryPoint;

JointTrajectoryPoint point(int seconds, unsigned nanoseconds, const std::vector<double> & positions) {
  JointTrajectoryPoint result;
  result.time_from_start.sec = seconds;
  result.time_from_start.nanosec = nanoseconds;
  result.positions = positions;
  result.velocities.assign(positions.size(), 0.0);
  result.accelerations.assign(positions.size(), 0.0);
  return result;
}

PourFixedTrajectory example() {
  PourFixedTrajectory fixed;
  fixed.end_angle_deg = 125.0;
  fixed.tilt_kind = "high";
  fixed.frame = "base_link";
  fixed.basket = {.44, -.2, .7, .19};
  fixed.start = {{"left_joint", .3}, {"right_joint", -.5}};
  fixed.trajectory.joint_names = {"right_joint", "left_joint"};
  fixed.trajectory.points = {point(0, 0, {-.5, .3}), point(0, 250000001, {.1, .3}),
      point(0, 500000000, {.4, .3}), point(1, 500000000, {.4, .3}), point(2, 0, {-.5, .3})};
  fixed.trajectory.points[1].velocities[0] = .2;
  fixed.trajectory.points[1].accelerations[0] = .00000000000000022;
  fixed.segment_names = {"pour_above", "pour_sweep", "pour_hold", "pour_return_line"};
  fixed.segment_end_times = {.250000001, .5, 1.5, 2.0};
  fixed.hold_start = .5;
  fixed.hold_end = 1.5;
  fixed.settings = {{"pour.angle_deg", "125.0"}, {"speeds.override", "false"},
      {"speeds.example", "[\"true\", \"string: # \\\\ sample\"]"}};
  fixed.generated = "2026-12-02T12:00:00Z";
  fixed.generator = {"return_via_raise=0.03", "return_via_fraction=0.5", "return_via_untilt=0.5"};
  return fixed;
}

void expect_same(const PourFixedTrajectory & expected, const PourFixedTrajectory & actual) {
  EXPECT_EQ(expected.end_angle_deg, actual.end_angle_deg);
  EXPECT_EQ(expected.tilt_kind, actual.tilt_kind);
  EXPECT_EQ(expected.frame, actual.frame);
  EXPECT_EQ(expected.basket, actual.basket);
  EXPECT_EQ(expected.start, actual.start);
  EXPECT_EQ(expected.trajectory, actual.trajectory);
  EXPECT_EQ(expected.segment_names, actual.segment_names);
  EXPECT_EQ(expected.segment_end_times, actual.segment_end_times);
  EXPECT_EQ(expected.hold_start, actual.hold_start);
  EXPECT_EQ(expected.hold_end, actual.hold_end);
  EXPECT_EQ(expected.settings, actual.settings);
  EXPECT_EQ(expected.generated, actual.generated);
  EXPECT_EQ(expected.generator, actual.generator);
}

TEST(PourFixedTrajectory, ParameterRoundTripWithPrefix) {
  const auto fixed = example();
  auto parameters = fixed.to_parameters("saved_pour");
  parameters.emplace_back("handover.other", true);
  std::string reason = "old reason";
  const auto copy = PourFixedTrajectory::from_parameters(parameters, reason, "saved_pour");
  ASSERT_TRUE(copy) << reason;
  EXPECT_TRUE(reason.empty());
  expect_same(fixed, *copy);
}

TEST(PourFixedTrajectory, ReadsParametersWithoutGenerator) {
  auto fixed = example();
  fixed.generator.clear();
  const auto parameters = fixed.to_parameters();
  EXPECT_TRUE(std::none_of(parameters.begin(), parameters.end(), [](const auto & parameter) {
    return parameter.get_name() == "pour_fixed.generator";
  }));
  std::string reason;
  const auto copy = PourFixedTrajectory::from_parameters(parameters, reason);
  ASSERT_TRUE(copy) << reason;
  expect_same(fixed, *copy);
}

TEST(PourFixedTrajectory, ReturnViaInterpolatesPositionAndTakesShortestRotation) {
  geometry_msgs::msg::Pose rise, home;
  rise.position.x = .2;
  rise.position.y = -.3;
  rise.position.z = .4;
  rise.orientation.w = 2;
  home.position.x = .6;
  home.position.y = .1;
  home.position.z = .6;
  home.orientation.z = home.orientation.w = -3;
  const auto via = return_via_pose(rise, home, .25, .06, .5);
  EXPECT_NEAR(via.position.x, .3, 1e-12);
  EXPECT_NEAR(via.position.y, -.2, 1e-12);
  EXPECT_NEAR(via.position.z, .51, 1e-12);
  EXPECT_DOUBLE_EQ(via.orientation.x, 0);
  EXPECT_DOUBLE_EQ(via.orientation.y, 0);
  const double half_angle = std::acos(-1.0) / 8;
  EXPECT_NEAR(via.orientation.z, std::sin(half_angle), 1e-12);
  EXPECT_NEAR(via.orientation.w, std::cos(half_angle), 1e-12);

  const auto first = return_via_pose(rise, home, 0, 0, 0);
  EXPECT_EQ(first.position, rise.position);
  EXPECT_DOUBLE_EQ(first.orientation.w, 1);
  const auto last = return_via_pose(rise, home, 1, 0, 1);
  EXPECT_EQ(last.position, home.position);
  EXPECT_NEAR(last.orientation.z, std::sqrt(.5), 1e-12);
  EXPECT_NEAR(last.orientation.w, std::sqrt(.5), 1e-12);

  home.orientation.z = 0;
  const auto same_rotation = return_via_pose(rise, home, .5, 0, .5);
  EXPECT_DOUBLE_EQ(same_rotation.orientation.z, 0);
  EXPECT_DOUBLE_EQ(same_rotation.orientation.w, 1);
}

TEST(PourFixedTrajectory, ReturnViaRejectsInvalidInputs) {
  geometry_msgs::msg::Pose pose;
  pose.orientation.w = 1;
  EXPECT_THROW(return_via_pose(pose, pose, -.01, 0, .5), std::invalid_argument);
  EXPECT_THROW(return_via_pose(pose, pose, 1.01, 0, .5), std::invalid_argument);
  EXPECT_THROW(return_via_pose(pose, pose, .5, -.01, .5), std::invalid_argument);
  EXPECT_THROW(return_via_pose(pose, pose, .5, .21, .5), std::invalid_argument);
  EXPECT_THROW(return_via_pose(pose, pose, .5, 0, -.01), std::invalid_argument);
  EXPECT_THROW(return_via_pose(pose, pose, .5, 0, 1.01), std::invalid_argument);
  const auto nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(return_via_pose(pose, pose, nan, 0, .5), std::invalid_argument);
  auto invalid = pose;
  invalid.position.z = nan;
  EXPECT_THROW(return_via_pose(pose, invalid, .5, 0, .5), std::invalid_argument);
  invalid = pose;
  invalid.orientation.w = 0;
  EXPECT_THROW(return_via_pose(invalid, pose, .5, 0, .5), std::invalid_argument);
  invalid.orientation.w = nan;
  EXPECT_THROW(return_via_pose(invalid, pose, .5, 0, .5), std::invalid_argument);
}

TEST(PourFixedTrajectory, ReadsGeneratedYamlWithRosParameterParser) {
  struct TemporaryDirectory {
    char path[64] = "/tmp/demo_1f_pour_fixed_XXXXXX";
    bool created{mkdtemp(path) != nullptr};
    ~TemporaryDirectory() {
      std::error_code error;
      if (created) std::filesystem::remove_all(path, error);
    }
  } directory;
  ASSERT_TRUE(directory.created);
  const auto path = (std::filesystem::path(directory.path) / "pour_fixed.yaml").string();
  const auto fixed = example();
  write_parameter_file(path, "handover_demo", fixed);
  const auto parameters = rclcpp::parameter_map_from_yaml_file(path);
  std::string reason;
  const auto copy = PourFixedTrajectory::from_parameters(parameters.at("/handover_demo"), reason);
  ASSERT_TRUE(copy) << reason;
  expect_same(fixed, *copy);
}

TEST(PourFixedTrajectory, WritesBaseMcapAndPreservesItOnInvalidInput) {
  char directory[] = "/tmp/demo_1f_mcap_XXXXXX";
  ASSERT_NE(mkdtemp(directory), nullptr);
  const auto path = std::string(directory) + "/base.mcap";
  auto fixed = example();
  write_base_mcap(path, fixed);
  auto invalid = fixed;
  invalid.trajectory.points.clear();
  EXPECT_THROW(write_base_mcap(path, invalid), std::invalid_argument);
  rosbag2_cpp::Reader reader;
  reader.open(path);
  ASSERT_TRUE(reader.has_next());
  EXPECT_EQ(reader.read_next()->topic_name, "/motion/metadata");
  ASSERT_TRUE(reader.has_next());
  fixed.trajectory.header.frame_id = fixed.frame;
  EXPECT_EQ(reader.read_next<JointTrajectory>(), fixed.trajectory);
  EXPECT_FALSE(reader.has_next());
  reader.close();
  std::filesystem::remove_all(directory);
}

TEST(PourFixedTrajectory, SlowsTimeAndDerivativesIncludingHold) {
  const auto original = example().trajectory;
  auto scaled = original;
  scale_time(scaled, 1.0);
  EXPECT_EQ(scaled, original);
  scale_time(scaled, .5);
  ASSERT_EQ(scaled.points.size(), original.points.size());
  EXPECT_EQ(scaled.points[1].time_from_start.nanosec, 500000002u);
  EXPECT_EQ(scaled.points[2].time_from_start.sec, 1);
  EXPECT_EQ(scaled.points[3].time_from_start.sec, 3);
  EXPECT_EQ(scaled.points[3].time_from_start.nanosec, 0u);
  EXPECT_EQ(scaled.points[1].positions, original.points[1].positions);
  EXPECT_DOUBLE_EQ(scaled.points[1].velocities[0], original.points[1].velocities[0] * .5);
  EXPECT_DOUBLE_EQ(scaled.points[1].accelerations[0], original.points[1].accelerations[0] * .25);
  for (double invalid : {0.0, -1.0, 1.01, std::numeric_limits<double>::quiet_NaN(), 1e-20}) {
    EXPECT_THROW(scale_time(scaled, invalid), std::invalid_argument);
  }
}

TEST(PourFixedTrajectory, ReplacesOnlyConstantColumnsAndClearsTheirDerivatives) {
  auto path = example().trajectory;
  path.points[1].positions[1] += 1e-10;
  path.points[1].velocities[1] = .04;
  path.points[1].accelerations[1] = -.02;
  const auto before = path;
  const std::map<std::string, double> measured{{"left_joint", .71}, {"right_joint", -.49}};
  replace_constant_joints(path, measured, {"right_joint"});
  for (size_t i = 0; i < path.points.size(); ++i) {
    EXPECT_EQ(path.points[i].time_from_start, before.points[i].time_from_start);
    EXPECT_DOUBLE_EQ(path.points[i].positions[0], before.points[i].positions[0]);
    EXPECT_DOUBLE_EQ(path.points[i].velocities[0], before.points[i].velocities[0]);
    EXPECT_DOUBLE_EQ(path.points[i].accelerations[0], before.points[i].accelerations[0]);
    EXPECT_DOUBLE_EQ(path.points[i].positions[1], .71);
    EXPECT_DOUBLE_EQ(path.points[i].velocities[1], 0);
    EXPECT_DOUBLE_EQ(path.points[i].accelerations[1], 0);
  }
  EXPECT_THROW(replace_constant_joints(path, {{"right_joint", -.49}}, {"right_joint"}),
      std::invalid_argument);
  for (auto & point : path.points) point.positions[0] = -.5;
  EXPECT_THROW(replace_constant_joints(path, measured, {"right_joint"}), std::invalid_argument);
}

TEST(PourFixedTrajectory, ReportsOnlyStoredSettingsAndLimitsTheMismatchList) {
  const std::map<std::string, std::string> stored{
      {"pour.a", "1"}, {"pour.b", "2"}, {"pour.c", "3"}, {"pour.d", "4"}};
  auto live = stored;
  live["pour.extra"] = "ignored";
  EXPECT_TRUE(settings_mismatch(stored, live).empty());
  live = {{"pour.a", "10"}};
  const auto reason = settings_mismatch(stored, live);
  EXPECT_NE(reason.find("pour.a (stored=1, live=10)"), std::string::npos);
  EXPECT_NE(reason.find("pour.b (stored=2, live=<missing>)"), std::string::npos);
  EXPECT_NE(reason.find("pour.c (stored=3, live=<missing>)"), std::string::npos);
  EXPECT_EQ(reason.find("pour.d (stored="), std::string::npos);
  EXPECT_NE(reason.find("4 mismatches total"), std::string::npos);
}

TEST(PourFixedTrajectory, IgnoresStoredSettingsThatDoNotShapeTheSweep) {
  // An older file stored every speeds.* and pour.* value.
  const std::map<std::string, std::string> stored{{"pour.angle_deg", "125.0"},
      {"speeds.pour.above.velocity", "0.4"}, {"speeds.override", "1.8"},
      {"speeds.approach.withdraw.velocity", "0.2"}, {"speeds.cup_pick.ptp.velocity", "0.35"},
      {"pour.shift", "-0.12"}, {"pour.clearance", "0.115"}, {"pour.design_angle_deg", "130.0"},
      {"pour.hold_duration", "2.0"}, {"pour.sweep_enabled", "true"},
      {"speeds.pour.round_trip_lower_raise.velocity", "0.08"}};
  const std::map<std::string, std::string> live{{"pour.angle_deg", "125.0"},
      {"speeds.pour.above.velocity", "0.4"}, {"speeds.override", "1.8"},
      {"speeds.cup_pick.ptp.velocity", "0.5"}, {"pour.shift", "-0.05"}};
  EXPECT_TRUE(settings_mismatch(stored, live).empty()) << settings_mismatch(stored, live);
  auto changed = live;
  changed["speeds.override"] = "1.4";
  EXPECT_NE(settings_mismatch(stored, changed).find("speeds.override"), std::string::npos);
  changed = live;
  changed["speeds.pour.above.velocity"] = "0.3";
  EXPECT_NE(settings_mismatch(stored, changed).find("speeds.pour.above.velocity"), std::string::npos);
}

TEST(PourFixedTrajectory, RejectsMalformedParameterRows) {
  const auto parameters = example().to_parameters();
  const auto reject = [&](const rclcpp::Parameter & replacement, const std::string & expected) {
    auto malformed = parameters;
    const auto field = std::find_if(malformed.begin(), malformed.end(), [&](const auto & parameter) {
      return parameter.get_name() == replacement.get_name();
    });
    ASSERT_NE(field, malformed.end());
    *field = replacement;
    std::string reason;
    EXPECT_FALSE(PourFixedTrajectory::from_parameters(malformed, reason));
    EXPECT_NE(reason.find(expected), std::string::npos) << reason;
  };
  reject(rclcpp::Parameter("pour_fixed.point_count", 6), "point_count");
  reject(rclcpp::Parameter("pour_fixed.positions", std::vector<double>{.1}), "length mismatch");
  std::vector<double> accelerations(10, 0.0);
  accelerations.back() = std::numeric_limits<double>::quiet_NaN();
  reject(rclcpp::Parameter("pour_fixed.accelerations", accelerations), "nonfinite");
  reject(rclcpp::Parameter("pour_fixed.time_from_start_ns",
      std::vector<int64_t>{0, 500000000, 250000000, 1500000000, 2000000000}), "strictly increasing");
  reject(rclcpp::Parameter("pour_fixed.time_from_start_ns",
      std::vector<int64_t>{0, 250000000, 250000000, 1500000000, 2000000000}), "strictly increasing");
  reject(rclcpp::Parameter("pour_fixed.start", std::vector<double>{-.49, .3}),
      "First point differs from start");
  reject(rclcpp::Parameter("pour_fixed.hold_end", 1.6), "stationary interval");
}

TEST(PourFixedTrajectory, SnapshotsSettingsThatAffectThePath) {
  const auto snapshot = settings_snapshot({rclcpp::Parameter("pour.angle_deg", 125.0),
      rclcpp::Parameter("speeds.override", false), rclcpp::Parameter("smooth_motion", true),
      rclcpp::Parameter("trajectory_sample_period", .01),
      rclcpp::Parameter("path_simplification_tolerance", .001),
      rclcpp::Parameter("robot_description_planning.joint_limits.joint.max_jerk", 9.0),
      rclcpp::Parameter("approach.cup_height", .081), rclcpp::Parameter("use_sim_time", true),
      rclcpp::Parameter("approach.refine_observe", true), rclcpp::Parameter("pour_fixed.start", true),
      rclcpp::Parameter("speeds.pour.above.velocity", .4),
      rclcpp::Parameter("speeds.approach.travel.velocity", .4),
      rclcpp::Parameter("speeds.default.velocity", .15), rclcpp::Parameter("pour.shift", -.12),
      rclcpp::Parameter("pour.sweep_enabled", true)});
  EXPECT_EQ(snapshot.size(), 8u);
  EXPECT_EQ(snapshot.at("speeds.pour.above.velocity"), "0.4");
  EXPECT_EQ(snapshot.count("speeds.approach.travel.velocity"), 0u);
  EXPECT_EQ(snapshot.count("speeds.default.velocity"), 0u);
  EXPECT_EQ(snapshot.count("pour.shift"), 0u);
  EXPECT_EQ(snapshot.count("pour.sweep_enabled"), 0u);
  EXPECT_EQ(snapshot.at("pour.angle_deg"), "125.0");
  EXPECT_EQ(snapshot.at("speeds.override"), "false");
  EXPECT_EQ(snapshot.at("smooth_motion"), "true");
  EXPECT_EQ(snapshot.at("trajectory_sample_period"), "0.01");
  EXPECT_EQ(snapshot.at("path_simplification_tolerance"), "0.001");
  EXPECT_EQ(snapshot.at("robot_description_planning.joint_limits.joint.max_jerk"), "9.0");
  EXPECT_EQ(snapshot.at("approach.cup_height"), "0.081");
  EXPECT_EQ(snapshot.count("use_sim_time"), 0u);
  EXPECT_EQ(snapshot.count("approach.refine_observe"), 0u);
  EXPECT_EQ(snapshot.count("pour_fixed.start"), 0u);
}

TEST(PourFixedTrajectory, WidensAndJoinsWithoutDuplicatingTheReturnStart) {
  JointTrajectory front, back;
  front.joint_names = {"right_joint"};
  front.points = {point(0, 0, {-.5}), point(0, 250000000, {0}), point(0, 500000000, {.4})};
  front.points[1].velocities[0] = .2;
  front.points[1].accelerations[0] = -.1;
  back.joint_names = {"right_joint", "left_joint"};
  back.points = {point(0, 0, {.4, .3}), point(0, 125000001, {.7, .3}), point(1, 0, {-.5, .3})};
  const std::vector<std::string> order = {"left_joint", "right_joint"};
  const auto joined = assemble_pour_fixed_path(front, back, order, example().start, 1.0);
  EXPECT_EQ(joined.joint_names, order);
  ASSERT_EQ(joined.points.size(), 6u);
  EXPECT_EQ(joined.points[1].velocities, (std::vector<double>{0, .2}));
  EXPECT_EQ(joined.points[1].accelerations, (std::vector<double>{0, -.1}));
  EXPECT_EQ(joined.points[2], point(0, 500000000, {.3, .4}));
  EXPECT_EQ(joined.points[3], point(1, 500000000, {.3, .4}));
  EXPECT_EQ(joined.points[4], point(1, 625000001, {.3, .7}));
  EXPECT_EQ(joined.points[5], point(2, 500000000, {.3, -.5}));
}

TEST(PourFixedTrajectory, RejectsAJumpOrMovingPointAtTheHoldSeam) {
  JointTrajectory front, back;
  front.joint_names = back.joint_names = {"right_joint"};
  front.points = {point(0, 0, {-.5}), point(1, 0, {.4})};
  back.points = {point(0, 0, {.4}), point(1, 0, {-.5})};
  const auto join = [&]() {
    return assemble_pour_fixed_path(front, back, {"right_joint"}, example().start, 1.0);
  };
  back.points.front().positions[0] = .40001;
  EXPECT_THROW(join(), std::invalid_argument);
  back.points.front().positions[0] = .4;
  back.points.front().velocities[0] = 1e-5;
  EXPECT_THROW(join(), std::invalid_argument);
  back.points.front().velocities[0] = 0;
  front.points.back().accelerations[0] = 1e-5;
  EXPECT_THROW(join(), std::invalid_argument);
}
} // namespace
} // namespace demo_1f
