#include "demo_1f/motions/handover/cup_handover_motion.hpp"
#include "demo_1f/motions/pick/pick_cup_motion.hpp"
#include "demo_1f/motions/place/approach_cup_motion.hpp"
#include "demo_1f/motions/place/refine_cup_motion.hpp"
#include "demo_1f/motions/place/place_cup_motion.hpp"
#include "demo_1f/motions/pour/cup_pour_motion.hpp"
#include "demo_1f/motions/pour/pour_geometry.hpp"
#include "demo_1f/runtime/execution/trajectory_smoother.hpp"
#include "demo_1f/runtime/geometry/tcp_roll.hpp"
#include "demo_1f/tasks/demo_recovery.hpp"
#include "demo_1f/tasks/task_manager.hpp"
#include <algorithm>
#include <functional>
#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <thread>
using namespace std::chrono_literals;

namespace demo_1f {
namespace {
class Environment : public ::testing::Environment {
  void SetUp() override {
    initialize_moveit_logging();
    int argc = 0;
    rclcpp::init(argc, nullptr);
  }

  void TearDown() override {
    rclcpp::shutdown();
  }
};

auto * environment = ::testing::AddGlobalTestEnvironment(new Environment);

ApproachConfig test_approach_config() {
  ApproachConfig c;
  c.travel_scale = c.travel_acceleration = .2;
  c.refine_speed = .06;
  c.refine_acceleration = .015;
  c.refine_correction_speed = .20;
  c.refine_correction_acceleration = .12;
  c.gripper_scale = c.gripper_acceleration = .15;
  c.view_travel = {.15, .1};
  return c;
}

PickCupConfig test_pick_config() {
  PickCupConfig c;
  c.speed = .12;
  c.acceleration = .4;
  c.insert_speed = .06;
  c.insert_acceleration = .015;
  c.lift_speed = .3;
  c.lift_acceleration = .4;
  c.place_carry = {.3, .3};
  c.place_linear = {.06, .015};
  return c;
}

PourConfig test_pour_config() {
  PourConfig c;
  c.ptp_speed = c.ptp_acceleration = .4;
  c.return_scale = {.4, .4};
  c.tilt_speed = .6;
  c.tilt_acceleration = .3;
  c.sweep_speed = .3;
  c.sweep_acceleration = .15;
  c.sweep_tilt_speed = .5;
  c.sweep_tilt_acceleration = .25;
  return c;
}

rclcpp::NodeOptions cup_speed_options(std::vector<rclcpp::Parameter> overrides = {}) {
  std::vector<rclcpp::Parameter> values{rclcpp::Parameter("speeds.override", 1.0)};
  const auto add = [&](const std::string & key, double velocity, double acceleration) {
    values.emplace_back("speeds." + key + ".velocity", velocity);
    values.emplace_back("speeds." + key + ".acceleration", acceleration);
  };
  const auto approach = test_approach_config();
  add("approach.travel", approach.travel_scale, approach.travel_acceleration);
  add("approach.refine_pitch", approach.refine_speed, approach.refine_acceleration);
  add("approach.refine_correction", approach.refine_correction_speed, approach.refine_correction_acceleration);
  add("approach.gripper", approach.gripper_scale, approach.gripper_acceleration);
  add("approach.view_line", .2, .1);
  add("approach.view_travel", approach.view_travel.velocity, approach.view_travel.acceleration);
  const auto pour = test_pour_config();
  add("pour.above", pour.ptp_speed, pour.ptp_acceleration);
  add("pour.return", pour.return_scale.velocity, pour.return_scale.acceleration);
  add("pour.tilt_lift_lin", pour.tilt_speed, pour.tilt_acceleration);
  add("pour.sweep_lin", pour.sweep_speed, pour.sweep_acceleration);
  add("pour.sweep_tilt_lift_mid", pour.sweep_tilt_speed, pour.sweep_tilt_acceleration);
  values.insert(values.end(), overrides.begin(), overrides.end());
  return rclcpp::NodeOptions().parameter_overrides(values);
}

TEST(ApproachGeometry, PreservesHeightAndCenterAssumptionWithoutExtraPadding) {
  ApproachConfig config = test_approach_config();
  geometry_msgs::msg::Pose body;
  body.position.z = .8;
  body.orientation.w = 1;
  std::string reason;
  auto target = approach_tcp_target(body, config, "left", .09, reason);
  ASSERT_TRUE(target) << reason;
  EXPECT_NEAR(target->position.z, .965, 1e-10);
  EXPECT_FALSE(approach_tcp_target(body, config, "left", .2, reason));
  auto scene = make_approach_scene({}, config, body, .09);
  const auto & cup = scene.world.collision_objects.front();
  EXPECT_NEAR(cup.primitives.front().dimensions[0], .165, 1e-10);
  EXPECT_NEAR(cup.primitive_poses.front().position.z, .8, 1e-10);
  EXPECT_NEAR(cup.primitives.front().dimensions[1], .054, 1e-10); // error capped at the margin
  EXPECT_TRUE(scene.robot_state.attached_collision_objects.empty());
  const auto small = make_approach_scene({}, config, body, .004);
  EXPECT_NEAR(small.world.collision_objects.front().primitives.front().dimensions[1], .048, 1e-10);
}

TEST(ApproachGeometry, CupViewPoseBehindAndAboveTheRim) {
  ApproachConfig config = test_approach_config();
  config.cup_height = .135;
  geometry_msgs::msg::Pose body; // 2026-12-09 saved rim (0.4215, 0.1888, 0.8572), z = cup middle
  body.position.x = .4215;
  body.position.y = .1888;
  body.position.z = .8572 - .135 / 2;
  body.orientation.w = 1;
  const auto left = cup_view_pose(body, config, "left");
  // 2026-12-09 offline IK check solved this TCP: (0.288, 0.322, 0.894)
  EXPECT_NEAR(left.position.x, .4215 - .188 * std::cos(-M_PI / 4), 1e-9);
  EXPECT_NEAR(left.position.y, .1888 - .188 * std::sin(-M_PI / 4), 1e-9);
  EXPECT_NEAR(left.position.z, .8572 + .037, 1e-9);
  EXPECT_NEAR(*tcp_pitch(left.orientation), 70 * M_PI / 180, 1e-6);
  EXPECT_NEAR(*tcp_yaw(left.orientation), -M_PI / 4, 1e-6);
  const auto right = cup_view_pose(body, config, "right"); // mirrored heading
  EXPECT_NEAR(*tcp_yaw(right.orientation), M_PI / 4, 1e-6);
  EXPECT_NEAR(right.position.y, .1888 - .188 * std::sin(M_PI / 4), 1e-9);
}

TEST(ApproachGeometry, ValidatesCupView) {
  ApproachConfig config = test_approach_config();
  EXPECT_TRUE(config.validate("left").empty()); // off by default
  config.cup_view = "on";
  EXPECT_TRUE(config.validate("left").empty());
  config.cup_view = "log";
  EXPECT_FALSE(config.validate("left").empty()); // only off and on
  config = test_approach_config();
  config.cup_view = "on";
  config.fixed_pose = false;
  EXPECT_FALSE(config.validate("left").empty()); // fixed PTP approach only
  config = test_approach_config();
  config.cup_view_pitch_deg = 85;
  EXPECT_FALSE(config.validate("left").empty());
  config = test_approach_config();
  config.cup_view_wait = 0;
  EXPECT_FALSE(config.validate("left").empty());
  config = test_approach_config();
  config.cup_view_max_shift = .31;
  EXPECT_FALSE(config.validate("left").empty());
}

TEST(ApproachGeometry, RejectsInvalidCupSceneSize) {
  ApproachConfig config = test_approach_config();
  EXPECT_TRUE(config.validate("left").empty());
  for (double radius : {0., -.01, .31, std::numeric_limits<double>::quiet_NaN()}) {
    config.scene_radius = radius;
    EXPECT_FALSE(config.validate("left").empty()) << radius;
  }
  config = test_approach_config();
  for (double margin : {-.001, .11, std::numeric_limits<double>::quiet_NaN()}) {
    config.scene_margin = margin;
    EXPECT_FALSE(config.validate("left").empty()) << margin;
  }
}

TEST(ApproachGeometry, RejectsInvalidConfiguration) {
  ApproachConfig config = test_approach_config();
  EXPECT_FALSE(config.validate("unknown").empty());
  for (double roll : {-1., 1., 91., std::numeric_limits<double>::quiet_NaN()}) {
    config.tcp_roll_limit_deg = roll;
    EXPECT_FALSE(config.validate("left").empty());
  }
}

TEST(ApproachGeometry, CupCheckSettingsAreValidated) {
  ApproachConfig config = test_approach_config();
  EXPECT_TRUE(config.validate("left").empty()); // Default off with refine_observe true.
  config.refine_observe = false;
  for (const std::string mode : {"off", "log", "on"}) {
    config.cup_check = mode;
    EXPECT_TRUE(config.validate("left").empty()) << mode;
  }
  config.refine_observe = true; // The check runs only before the in-place release.
  EXPECT_FALSE(config.validate("left").empty());
  config.refine_observe = false;
  config.cup_check = "maybe";
  EXPECT_FALSE(config.validate("left").empty());
  config.cup_check = "on";
  const auto valid = config;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const auto & baseline : std::vector<std::vector<double>>{{.001}, {.021, 0}, {nan, 0}}) {
    config.cup_check_baseline_xy = baseline;
    EXPECT_FALSE(config.validate("left").empty()) << baseline.size();
  }
  config = valid;
  for (const auto & [release, correct] : std::vector<std::pair<double, double>>{
           {0., .03}, {.03, .03}, {.01, .036}, {nan, .03}}) {
    config.cup_check_release_max = release;
    config.cup_check_correct_max = correct;
    EXPECT_FALSE(config.validate("left").empty()) << release << " " << correct;
  }
  config = valid;
  for (const auto & [frames, found] : std::vector<std::pair<int, int>>{{10, 0}, {10, 11}, {31, 6}}) {
    config.cup_check_frames = frames;
    config.cup_check_min_found = found;
    EXPECT_FALSE(config.validate("left").empty()) << frames << " " << found;
  }
  config = valid;
  for (int absent : {0, 11}) { // frames 10
    config.cup_check_min_absent = absent;
    EXPECT_FALSE(config.validate("left").empty()) << absent;
  }
  config.cup_check_min_absent = 10;
  EXPECT_TRUE(config.validate("left").empty());
  config = valid;
  for (double agree : {0., -.001, .011, nan}) { // release_max .010
    config.cup_check_agree = agree;
    EXPECT_FALSE(config.validate("left").empty()) << agree;
  }
  config.cup_check_agree = .010;
  EXPECT_TRUE(config.validate("left").empty());
  config = valid;
  for (double wait : {0., 3.5, nan}) {
    config.cup_check_wait = wait;
    EXPECT_FALSE(config.validate("left").empty()) << wait;
  }
  config.cup_check_wait = 3;
  EXPECT_TRUE(config.validate("left").empty());
}

TEST(ApproachGeometry, CupCheckParametersLoadReadOnly) {
  const auto options = cup_speed_options({rclcpp::Parameter("approach.cup_check", "log"),
      rclcpp::Parameter("approach.cup_check_baseline_xy", std::vector<double>{-.005, -.009}),
      rclcpp::Parameter("approach.cup_check_release_max", .012),
      rclcpp::Parameter("approach.cup_check_frames", 8),
      rclcpp::Parameter("approach.cup_check_min_found", 5),
      rclcpp::Parameter("approach.cup_check_min_absent", 4),
      rclcpp::Parameter("approach.cup_check_agree", .002)});
  auto node = std::make_shared<rclcpp::Node>("approach_cup_check_config", options);
  const auto config = load_approach_config(*node, SpeedConfig(*node));
  EXPECT_EQ(config.cup_check, "log");
  EXPECT_EQ(config.cup_check_baseline_xy, (std::vector<double>{-.005, -.009}));
  EXPECT_DOUBLE_EQ(config.cup_check_release_max, .012);
  EXPECT_EQ(config.cup_check_frames, 8);
  EXPECT_EQ(config.cup_check_min_found, 5);
  EXPECT_EQ(config.cup_check_min_absent, 4);
  EXPECT_DOUBLE_EQ(config.cup_check_agree, .002);
  EXPECT_TRUE(node->describe_parameter("approach.cup_check").read_only);
  EXPECT_TRUE(node->describe_parameter("approach.cup_check_frames").read_only);
  EXPECT_TRUE(node->describe_parameter("approach.cup_check_min_absent").read_only);
  EXPECT_TRUE(node->describe_parameter("approach.cup_check_agree").read_only);
  auto defaults = std::make_shared<rclcpp::Node>("approach_cup_check_defaults", cup_speed_options());
  const auto loaded = load_approach_config(*defaults, SpeedConfig(*defaults));
  EXPECT_EQ(loaded.cup_check, "off");
  EXPECT_EQ(loaded.cup_check_baseline_xy, (std::vector<double>{.001, -.005}));
  EXPECT_EQ(loaded.cup_check_frames, 10);
  EXPECT_EQ(loaded.cup_check_min_found, 6);
  EXPECT_EQ(loaded.cup_check_min_absent, 3);
  EXPECT_DOUBLE_EQ(loaded.cup_check_correct_max, .030);
  EXPECT_DOUBLE_EQ(loaded.cup_check_wait, 1.0);
  EXPECT_DOUBLE_EQ(loaded.cup_check_agree, .003);
}

// Found frames with -2/0/+2 mm jitter around raw (dx, dy) mm; other frames carry junk.
// After the found frames come `absent` ABSENT frames, then UNCLEAR ones.
std::vector<RimSample> rim_frames(int found, int total, double dx_mm, double dy_mm, int absent = 0) {
  std::vector<RimSample> samples;
  for (int i = 0; i < total; ++i) {
    const double jitter = (i % 3 - 1) * .002;
    if (i < found) samples.push_back({true, dx_mm / 1000 + jitter, dy_mm / 1000 - jitter});
    else samples.push_back({false, .5, -.5, i < found + absent});
  }
  return samples;
}

RimCheck judge_frames(const std::vector<RimSample> & samples) {
  return judge_cup_rim(samples, .001, -.005, .010, .030, 6, 3); // approach.yaml values.
}

TEST(CupRimCheck, ReleasesNearTheBaseline) {
  const auto check = judge_frames(rim_frames(8, 10, 2, -6));
  EXPECT_EQ(check.verdict, RimVerdict::Release) << check.detail;
  EXPECT_NEAR(check.dx, .001, 1e-9);
  EXPECT_NEAR(check.dy, -.001, 1e-9);
  EXPECT_EQ(check.found, 8);
  EXPECT_EQ(check.frames, 10);
  EXPECT_EQ(check.detail.rfind("RELEASE", 0), 0u);
}

TEST(CupRimCheck, CorrectsAModerateOffset) {
  const auto check = judge_frames(rim_frames(10, 10, 21, -5));
  EXPECT_EQ(check.verdict, RimVerdict::Correct) << check.detail;
  EXPECT_NEAR(check.dx, .020, 1e-9);
  EXPECT_NEAR(check.dy, 0, 1e-9);
  EXPECT_NEAR(check.distance, .020, 1e-9);
}

TEST(CupRimCheck, StopsWhenTooFewFoundAndEnoughAbsent) {
  const auto check = judge_frames(rim_frames(2, 9, 1, -5, 3));
  EXPECT_EQ(check.verdict, RimVerdict::Stop);
  EXPECT_EQ(check.found, 2);
  EXPECT_EQ(check.absent, 3);
  EXPECT_EQ(check.detail, "STOP not found: found 2 absent 3 of 9");
}

TEST(CupRimCheck, OccludedRimIsUnclear) {
  // 2026-12-07: the held cell hides the rim; frames are neither FOUND nor ABSENT.
  auto check = judge_frames(rim_frames(5, 10, 1, -5, 2));
  EXPECT_EQ(check.verdict, RimVerdict::Unclear);
  EXPECT_EQ(check.found, 5);
  EXPECT_EQ(check.absent, 2);
  EXPECT_EQ(check.detail, "UNCLEAR occluded: found 5 absent 2 of 10");
  EXPECT_EQ(std::string(rim_verdict_name(check.verdict)), "UNCLEAR");
  check = judge_frames(rim_frames(2, 9, 1, -5));
  EXPECT_EQ(check.verdict, RimVerdict::Unclear) << check.detail;
  EXPECT_EQ(judge_frames({}).verdict, RimVerdict::Unclear);
  // ABSENT flags on FOUND frames do not count as absent.
  std::vector<RimSample> found_flagged(3, RimSample{true, .001, -.005, true});
  EXPECT_EQ(judge_frames(found_flagged).absent, 0);
}

TEST(CupRimCheck, StopsWhenTheCupMovedTooFar) {
  const auto check = judge_frames(rim_frames(10, 10, 37, -5));
  EXPECT_EQ(check.verdict, RimVerdict::Stop);
  EXPECT_NEAR(check.distance, .036, 1e-9);
  EXPECT_NE(check.detail.find("moved too far"), std::string::npos) << check.detail;
}

TEST(CupRimCheck, SubtractsTheBaselineFromPerAxisEvenCountMedians) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  // Found x .001 .002 .003 .010 -> .0025; y 0 0 .004 .004 -> .002. Junk is ignored.
  const std::vector<RimSample> samples{{true, .001, 0}, {true, .010, .004}, {false, .5, .5},
      {true, .002, 0}, {true, nan, 0}, {true, .003, .004}};
  const auto check = judge_cup_rim(samples, .0005, .001, .010, .030, 4, 3);
  EXPECT_EQ(check.found, 4);
  EXPECT_EQ(check.frames, 6);
  EXPECT_NEAR(check.dx, .002, 1e-12);
  EXPECT_NEAR(check.dy, .001, 1e-12);
  EXPECT_NEAR(check.distance, std::hypot(.002, .001), 1e-12);
  EXPECT_EQ(check.verdict, RimVerdict::Release);
  // Too few FOUND and no ABSENT frame: unclear, not a stop.
  EXPECT_EQ(judge_cup_rim(samples, 0, 0, .010, .030, 5, 1).verdict, RimVerdict::Unclear);
}

// One window's verdict with the given offset after the baseline (mm).
RimCheck rim_window(RimVerdict verdict, double dx_mm, double dy_mm) {
  RimCheck check;
  check.verdict = verdict;
  check.dx = dx_mm / 1000;
  check.dy = dy_mm / 1000;
  check.distance = std::hypot(check.dx, check.dy);
  check.detail = rim_verdict_name(verdict);
  return check;
}

TEST(CupRimCheck, RecheckReleasesUnlessBothWindowsAgreeToAct) {
  const auto correct = rim_window(RimVerdict::Correct, 20, 0);
  for (const auto second : {RimVerdict::Release, RimVerdict::Unclear}) {
    const auto check = combine_cup_rim(correct, rim_window(second, 2, 0), .003);
    EXPECT_EQ(check.verdict, RimVerdict::Release) << check.detail;
  }
  // Two corrections 2 mm apart: correct by the mean.
  auto check = combine_cup_rim(correct, rim_window(RimVerdict::Correct, 18, 0), .003);
  EXPECT_EQ(check.verdict, RimVerdict::Correct) << check.detail;
  EXPECT_NEAR(check.dx, .019, 1e-12);
  EXPECT_NEAR(check.dy, 0, 1e-12);
  EXPECT_NEAR(check.distance, .019, 1e-12);
  EXPECT_EQ(check.detail.rfind("CORRECT mean", 0), 0u) << check.detail;
  // 5 mm apart: disagreeing corrections stop.
  check = combine_cup_rim(correct, rim_window(RimVerdict::Correct, 20, 5), .003);
  EXPECT_EQ(check.verdict, RimVerdict::Stop);
  EXPECT_NE(check.detail.find("disagree"), std::string::npos) << check.detail;
  const auto stop = rim_window(RimVerdict::Stop, 40, 0);
  EXPECT_EQ(combine_cup_rim(stop, stop, .003).verdict, RimVerdict::Stop);
  EXPECT_EQ(combine_cup_rim(correct, stop, .003).verdict, RimVerdict::Stop);
  EXPECT_EQ(combine_cup_rim(stop, correct, .003).verdict, RimVerdict::Stop);
}

TEST(HeadCupTracking, SavesOnlyConfiguredSource) {
  HeadCupTracker tracker({.08, .005, .15, "wrist_left_init"});
  CupState sample;
  auto & o = sample.observation;
  o.observation_type = msg::CupObservation::BODY;
  o.header.frame_id = "base_link";
  o.cup_id = "cup";
  o.valid = true;
  o.body_position.x = .5;
  o.inner_radius = .08;
  o.position_error = .09;
  o.confidence = 1;
  const auto start = Clock::now();
  int frame = 0;
  auto observe = [&](const std::string & source) {
    for (int i = 0; i < 3; ++i, ++frame) {
      o.source = source;
      o.header.stamp = rclcpp::Time(1'000'000'000LL + frame * 200'000'000LL);
      sample.received = start + std::chrono::milliseconds(200 * frame);
      tracker.observe(sample);
    }
  };
  observe("head");
  EXPECT_FALSE(tracker.last_known("cup"));
  observe("wrist_left_init");
  ASSERT_TRUE(tracker.last_known("cup"));
  EXPECT_NEAR(tracker.last_known("cup")->observation.body_position.x, .5, 1e-12);
}

TEST(ApproachGeometry, LowersTargetWithoutMovingCupCollisionGeometry) {
  ApproachConfig config = test_approach_config();
  config.offset_z = -.05;
  config.forward_offset = 0; // The heading shift has its own test.
  geometry_msgs::msg::Pose body;
  body.position.x = .5;
  body.position.y = .2;
  body.position.z = .8;
  body.orientation.w = 1;
  std::string reason;
  for (const std::string arm : {"left", "right"}) {
    const auto target = approach_tcp_target(body, config, arm, .01, reason);
    ASSERT_TRUE(target) << reason;
    EXPECT_NEAR(target->position.x, .5, 1e-10);
    EXPECT_NEAR(target->position.y, .2, 1e-10);
    EXPECT_NEAR(target->position.z, .915, 1e-10);
  }
  const auto scene = make_approach_scene({}, config, body, .01);
  const auto & cup = scene.world.collision_objects.front();
  EXPECT_NEAR(cup.primitives.front().dimensions[0], .165, 1e-10);
  EXPECT_NEAR(cup.primitive_poses.front().position.z, .8, 1e-10);
  for (double offset : {-.31, .31, std::numeric_limits<double>::quiet_NaN()}) {
    config.offset_z = offset;
    EXPECT_FALSE(approach_tcp_target(body, config, "left", .01, reason));
  }
}

TEST(ApproachGeometry, TargetsConfiguredHeadingMirroredForRightHand) {
  ApproachConfig config = test_approach_config();
  geometry_msgs::msg::Pose body;
  body.orientation.w = 1;
  std::string reason;
  auto target = approach_tcp_target(body, config, "left", .01, reason);
  ASSERT_TRUE(target) << reason;
  EXPECT_NEAR(target->orientation.w, 1, 1e-10); // Limit zero keeps the placeholder.
  config.tcp_yaw_limit_deg = 10;
  for (const std::string arm : {"left", "right"}) {
    target = approach_tcp_target(body, config, arm, .01, reason);
    ASSERT_TRUE(target) << reason;
    const auto yaw = tcp_yaw(target->orientation);
    ASSERT_TRUE(yaw);
    EXPECT_NEAR(*yaw, (arm == "left" ? -1 : 1) * M_PI / 4, 1e-9);
    EXPECT_TRUE(tcp_yaw_is_inward(*yaw, arm));
  }
  config.tcp_yaw_limit_deg = 3;
  EXPECT_FALSE(approach_tcp_target(body, config, "left", .01, reason));
}

TEST(ApproachGeometry, FixedPosePitchAndForwardOffsetAreValidated) {
  ApproachConfig config = test_approach_config();
  config.tcp_pitch_min_deg = 20;
  config.tcp_pitch_limit_deg = 60;
  EXPECT_TRUE(config.validate("left").empty());
  for (double pitch : {10., 65., std::numeric_limits<double>::quiet_NaN()}) {
    config.tcp_pitch_deg = pitch;
    EXPECT_FALSE(config.validate("left").empty()) << pitch;
  }
  config.fixed_pose = false; // The fixed pitch is unused without the fixed pose.
  config.tcp_pitch_deg = 65;
  EXPECT_TRUE(config.validate("left").empty());
  config.fixed_pose = true;
  config.tcp_pitch_deg = 40;
  for (double offset : {-.01, .07, std::numeric_limits<double>::quiet_NaN()}) {
    config.forward_offset = offset;
    EXPECT_FALSE(config.validate("left").empty()) << offset;
  }
  config.forward_offset = .06;
  EXPECT_TRUE(config.validate("left").empty());
}

TEST(ApproachGeometry, FixedPoseParametersLoadReadOnly) {
  const auto options = cup_speed_options({rclcpp::Parameter("approach.fixed_pose", false),
      rclcpp::Parameter("approach.tcp_pitch_deg", 30.0),
      rclcpp::Parameter("approach.forward_offset", .01)});
  auto node = std::make_shared<rclcpp::Node>("approach_fixed_pose_config", options);
  const auto config = load_approach_config(*node, SpeedConfig(*node));
  EXPECT_FALSE(config.fixed_pose);
  EXPECT_DOUBLE_EQ(config.tcp_pitch_deg, 30.0);
  EXPECT_DOUBLE_EQ(config.forward_offset, .01);
  EXPECT_TRUE(node->describe_parameter("approach.fixed_pose").read_only);
  auto defaults = std::make_shared<rclcpp::Node>("approach_fixed_pose_defaults", cup_speed_options());
  const auto loaded = load_approach_config(*defaults, SpeedConfig(*defaults));
  EXPECT_TRUE(loaded.fixed_pose);
  EXPECT_DOUBLE_EQ(loaded.tcp_pitch_deg, 40.0);
  EXPECT_DOUBLE_EQ(loaded.forward_offset, .025);
}

TEST(ApproachGeometry, FixedPoseShiftsAlongTheHeadingAndMatchesTheGoalBands) {
  ApproachConfig config = test_approach_config(); // approach.yaml ranges.
  config.tcp_roll_limit_deg = 10;
  config.tcp_pitch_min_deg = 20;
  config.tcp_pitch_limit_deg = 60;
  geometry_msgs::msg::Pose body;
  body.position.x = .5;
  body.position.y = .2;
  body.position.z = .8;
  body.orientation.w = 1;
  std::string reason;
  const double shift = .025 * std::cos(M_PI / 4);
  for (const std::string arm : {"left", "right"}) {
    const auto target = approach_tcp_target(body, config, arm, .01, reason);
    ASSERT_TRUE(target) << reason;
    // Left yaw -45: +x, -y; the right hand mirrors to +x, +y.
    EXPECT_NEAR(target->position.x, .5 + shift, 1e-9) << arm;
    EXPECT_NEAR(target->position.y, .2 + (arm == "left" ? -shift : shift), 1e-9) << arm;
    const auto q = approach_fixed_orientation(config, arm);
    const auto pitch = tcp_pitch(q);
    const auto yaw = tcp_yaw(q);
    const auto roll = tcp_roll(q);
    ASSERT_TRUE(pitch && yaw && roll);
    EXPECT_NEAR(*pitch, 40 * M_PI / 180, 1e-9); // Positive: hand forward points down.
    EXPECT_GE(*pitch, config.tcp_pitch_min_deg * M_PI / 180);
    EXPECT_LE(*pitch, config.tcp_pitch_limit_deg * M_PI / 180);
    EXPECT_NEAR(*yaw, (arm == "left" ? -1 : 1) * M_PI / 4, 1e-9);
    EXPECT_TRUE(tcp_yaw_is_inward(*yaw, arm));
    EXPECT_LE(std::abs(*roll), config.tcp_roll_limit_deg * M_PI / 180);
  }
}

TEST(ApproachGeometry, RejectsInconsistentMinimumPitch) {
  ApproachConfig config = test_approach_config();
  config.tcp_pitch_limit_deg = 60;
  config.tcp_pitch_min_deg = 20;
  EXPECT_TRUE(config.validate("left").empty());
  config.tcp_pitch_downward_only = false;
  EXPECT_FALSE(config.validate("left").empty());
  config.tcp_pitch_downward_only = true;
  for (double minimum : {-1., 58., 60., 70., std::numeric_limits<double>::quiet_NaN()}) {
    config.tcp_pitch_min_deg = minimum;
    EXPECT_FALSE(config.validate("left").empty());
  }
}

class Executor : public ExecutorPort {
public:
  bool ready(const MotionSequence &, std::string &) const override {
    return stationary;
  }

  bool start(const Step & s) override {
    steps.push_back(s);
    current = {ExecutionState::Running, {}, {}, s.name};
    return true;
  }

  bool start_sequence(const std::vector<Step> & sequence) override {
    if (!sequence_supported) return false; // As the port default: nothing started.
    continuous.push_back(sequence);
    steps.insert(steps.end(), sequence.begin(), sequence.end());
    current = {ExecutionState::Running, {}, {}, sequence.front().name};
    return true;
  }

  bool start_stored(const SmoothPath & path, const std::vector<Step> & sequence) override {
    ++stored_calls;
    if (!accept_stored) {
      current = {ExecutionState::Failed, "INVALID_COMMAND", "stored start rejected"};
      return false;
    }
    stored_path = path;
    stored_steps = sequence;
    current = {ExecutionState::Running, {}, {}, sequence.front().name};
    return true;
  }

  bool start_paired(const Step &, const std::vector<Step> &) override {
    ++paired_calls;
    return false; // As before motion: the approach falls back to one step at a time.
  }

  void succeed_step() {
    const auto completed = steps.back().name;
    current = {ExecutionState::Succeeded, {}, {}, completed, completed};
  }

  void tick() override { ++ticks; }

  void cancel(const std::string & code, const std::string & reason) override {
    ++cancels;
    current = {ExecutionState::Cancelled, code, reason};
  }

  ExecutionResult result() const override {
    return current;
  }

  std::optional<std::vector<double>> planned_step_end(
      const std::string & step, const std::string & arm) const override {
    if (step != "PICK_LIFT" || arm != "left") return std::nullopt;
    return planned_lift;
  }

  std::optional<std::vector<double>> planned_lift; // Blended pick: the planned lift end.
  bool stationary = true;
  bool sequence_supported = true;
  int paired_calls = 0;
  int ticks = 0;
  int stored_calls = 0, cancels = 0;
  bool accept_stored = true;
  SmoothPath stored_path;
  std::vector<Step> stored_steps;
  ExecutionResult current;
  std::vector<Step> steps;
  std::vector<std::vector<Step>> continuous;
};

class Scene : public ApproachScenePort {
public:
  bool ready() const override {
    return !pending;
  }

  bool apply(const moveit_msgs::msg::PlanningScene & s) override {
    scenes.push_back(s);
    pending = true;
    return true;
  }

  ExecutionResult poll() override {
    if (!finish) {
      return {ExecutionState::Running, {}, {}};
    }
    pending = false;
    return outcome;
  }

  bool pending = false, finish = true;
  ExecutionResult outcome{ExecutionState::Succeeded, {}, {}};
  std::vector<moveit_msgs::msg::PlanningScene> scenes;
};

class ApproachFixture : public ::testing::Test {
protected:
  void SetUp() override {
    static int index = 0;
    node = std::make_shared<rclcpp::Node>("approach_test_" + std::to_string(++index));
    robot.require_tcp_tf = false;
    robot.gripper_stop_mode = "velocity";
    robot.state_max_age = 1;
    for (const std::string side : {"left", "right"}) {
      ArmConfig a;
      a.name = side;
      a.joints = {side + "_joint"};
      a.gripper_joint = side + "_grip";
      a.tcp = node->get_name() + std::string("_") + side + "_tcp";
      robot.arms[side] = a;
    }
    config = test_approach_config();
    config.refine_view_wait = .001;
    config.inner_radius = .08;
    config.observation_timeout = .2;
    config.tcp_yaw_inward_only = false;
    config.tcp_roll_limit_deg = 0;
    config.tcp_pitch_limit_deg = 0;
    config.tcp_pitch_downward_only = false;
    config.fixed_pose = false; // Existing approach tests use the OMPL range goal; fixed tests opt in.
    config.forward_offset = 0;
    context = std::make_unique<RobotContext>(*node, robot,
        HeadCupTrackConfig{config.inner_radius, config.wall_thickness, config.max_position_error});
    motion = std::make_unique<ApproachCupMotion>(robot, config, *context, executor, scene);
    refinement = std::make_unique<RefineCupMotion>(robot, config, *context, executor, scene);
    broadcaster = std::make_unique<tf2_ros::StaticTransformBroadcaster>(node);
    ros.add_node(node);
    feedback();
  }

  void feedback(double grip = .8, double gripper_velocity = 0) {
    sensor_msgs::msg::JointState j;
    j.header.stamp = node->now();
    for (const auto & [side, a] : robot.arms) {
      j.name.push_back(a.joints[0]);
      j.position.push_back(arm_joint);
      j.velocity.push_back(0);
      j.name.push_back(a.gripper_joint);
      j.position.push_back(grip);
      j.velocity.push_back(gripper_velocity);
    }
    context->observe_joints(j);
  }

  void observe(const std::string & source,
      double shift = 0,
      bool valid = true,
      double error = .09,
      int frames = 1,
      const std::string & detail = "") {
    msg::CupObservation o;
    o.observation_type = msg::CupObservation::BODY;
    o.header.frame_id = robot.planning_frame;
    o.source = source;
    o.cup_id = "cup";
    o.valid = valid;
    o.body_position.x = .54 + shift;
    o.body_position.z = .84;
    o.inner_radius = .08;
    o.position_error = error;
    o.confidence = 1;
    o.detail = detail;
    for (int i = 0; i < frames; ++i) {
      o.header.stamp = node->now();
      context->observe_cup(o);
      std::this_thread::sleep_for(1ms);
    }
  }

  void capture_initial() {
    for (int i = 0; i < 3; ++i) {
      observe("head");
      motion->tick();
    }
  }

  bool relaxed_pick_arrival = false;
  double arm_joint = 0; // Measured arm joint position reported by feedback().

  void complete() {
    if (executor.current.state == ExecutionState::Running) {
      auto s = executor.steps.back();
      if (s.target.size() == 7) {
        geometry_msgs::msg::TransformStamped tf;
        tf.header.frame_id = robot.planning_frame;
        tf.child_frame_id = robot.arms.at(s.arm).tcp;
        tf.header.stamp = node->now();
        tf.transform.translation.x = s.target[0];
        tf.transform.translation.y = s.target[1];
        tf.transform.translation.z = s.target[2];
        tf.transform.rotation.x = s.target[3];
        tf.transform.rotation.y = s.target[4];
        tf.transform.rotation.z = s.target[5];
        tf.transform.rotation.w = s.target[6];
        if (s.tcp_roll_limit > 0 && s.tcp_yaw_limit == 0) {
          tf.transform.rotation = geometry_msgs::msg::Quaternion{};
          tf.transform.rotation.y = -std::sin(M_PI / 4);
          tf.transform.rotation.w = std::cos(M_PI / 4);
        }
        if (relaxed_pick_arrival && s.name == "PICK_PREGRASP") {
          const double yaw = *tcp_yaw(tf.transform.rotation) + 8 * M_PI / 180;
          tf2::Quaternion hand, axes;
          hand.setRPY(4 * M_PI / 180, 5 * M_PI / 180, yaw);
          axes.setRPY(0, -M_PI / 2, 0);
          tf.transform.rotation = tf2::toMsg(hand * axes);
        }
        broadcaster->sendTransform(tf);
        for (int i = 0; i < 3; ++i) {
          ros.spin_some();
          std::this_thread::sleep_for(2ms);
        }
      }
      executor.succeed_step();
    }
  }

  bool start(const std::string & arm = "right") {
    std::string reason;
    return motion->start(arm, "cup", reason);
  }

  void advance(const std::string & desired) {
    for (int i = 0; i < 60 && motion->running(); ++i) {
      if (context->snapshot().phase == desired) {
        return;
      }
      feedback();
      observe("head");
      complete();
      motion->tick();
    }
    ASSERT_EQ(context->snapshot().phase, desired) << motion->result().detail;
  }

  // initial_pose sequence: the left arm joint at 0 (feedback() reports arm_joint).
  void initial_pose_at_zero() {
    Step observe;
    observe.name = "observe_robot";
    observe.type = "joint";
    observe.arm = "left";
    observe.target = {0};
    observe.tolerance = .02;
    robot.motion_sequences["initial_pose"].steps = {observe};
  }

  void shoulder_for_pick() {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.frame_id = robot.planning_frame;
    tf.header.stamp = node->now();
    tf.transform.rotation.w = 1;
    for (const auto & side : {"l", "r"}) {
      tf.child_frame_id = std::string("arm_") + side + "_link1";
      tf.transform.translation.y = std::string(side) == "l" ? .1045 : -.1045;
      broadcaster->sendTransform(tf);
    }
    for (int i = 0; i < 10; ++i) {
      ros.spin_some();
      std::this_thread::sleep_for(2ms);
    }
  }

  void tcp_for_refinement(
      const std::string & side = "left", double x = .5, double y = 0, double z = 1.) {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.frame_id = robot.planning_frame;
    tf.child_frame_id = robot.arms.at(side).tcp;
    tf.header.stamp = node->now();
    tf.transform.translation.x = x;
    tf.transform.translation.y = y;
    tf.transform.translation.z = z;
    tf2::Quaternion q;
    q.setRPY(0, -M_PI / 2, 0);
    tf.transform.rotation = tf2::toMsg(q);
    broadcaster->sendTransform(tf);
    tf.child_frame_id = side == "left" ? "arm_l_link6" : "arm_r_link6";
    // Distinct wrist origin verifies that pickup does not use TCP position.
    tf.transform.translation.x -= .1;
    broadcaster->sendTransform(tf);
    for (int i = 0; i < 10; ++i) {
      ros.spin_some();
      std::this_thread::sleep_for(2ms);
    }
  }

  void wrist(bool valid,
      const std::string & detail = "NO_CANDIDATE: empty",
      double x = .54,
      double age = 0,
      const std::string & arm = "left", double confidence = .7) {
    msg::CupObservation o;
    o.header.frame_id = robot.planning_frame;
    o.header.stamp = node->now() - rclcpp::Duration::from_seconds(age);
    o.source = "wrist_" + arm;
    o.cup_id = "cup";
    o.observation_type = 2;
    o.valid = valid;
    o.detail = detail;
    o.body_position.x = x;
    o.body_position.z = .9;
    o.inner_radius = config.inner_radius;
    o.position_error = .008;
    o.confidence = confidence;
    context->observe_cup(o);
    std::this_thread::sleep_for(1ms);
  }

  // wrist_cup_check.py frame: rim center (saved cup + mm offset) at the saved rim height.
  // Not found: detail ABSENT when absent, else UNCLEAR.
  void rim_check(bool found, double dx_mm, double dy_mm, bool absent = false) {
    msg::CupObservation o;
    o.header.frame_id = robot.planning_frame;
    o.header.stamp = node->now();
    o.source = "wrist_left_check";
    o.cup_id = "cup";
    o.observation_type = msg::CupObservation::BODY;
    o.valid = found;
    o.detail = found ? "FOUND: test" : absent ? "ABSENT: test" : "UNCLEAR: test";
    o.body_position.x = .54 + dx_mm / 1000;
    o.body_position.y = dy_mm / 1000;
    o.body_position.z = .84 + config.cup_height / 2;
    o.inner_radius = config.inner_radius;
    o.position_error = .09;
    o.confidence = .8;
    context->observe_cup(o);
    std::this_thread::sleep_for(1ms);
  }

  // Saved cup at (.54, 0, .84) and the cup check enabled; returns once CHECK_CUP_RIM began.
  void start_cup_check(const std::string & mode, bool execute = true) {
    config.refine_observe = false;
    config.cup_check = mode;
    tcp_for_refinement(); // TCP (.5, 0, 1): above the saved rim at .9225.
    observe("head", 0, true, .09, 3);
    std::string reason;
    ASSERT_TRUE(refinement->start("left", "cup", reason, execute)) << reason;
    feedback();
    refinement->tick();
    ASSERT_EQ(context->snapshot().phase, "CHECK_CUP_RIM") << refinement->result().detail;
  }

  rclcpp::Node::SharedPtr node;
  Config robot = [] {
    Config c;
    c.velocity_scale = c.acceleration_scale = .1;
    return c;
  }();
  ApproachConfig config = test_approach_config();
  std::unique_ptr<RobotContext> context;
  Executor executor;
  Scene scene;
  std::unique_ptr<ApproachCupMotion> motion;
  std::unique_ptr<RefineCupMotion> refinement;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster;
  rclcpp::executors::SingleThreadedExecutor ros;
};

geometry_msgs::msg::Point point_xy(double x, double y) {
  geometry_msgs::msg::Point p;
  p.x = x;
  p.y = y;
  p.z = .75;
  return p;
}

TEST(PlaceAim, FirstPickBecomesTheReference) {
  const auto aim = place_aim(point_xy(.40, .20), std::nullopt, .03);
  EXPECT_TRUE(aim.new_reference);
  EXPECT_EQ(aim.dx, 0);
  EXPECT_EQ(aim.dy, 0);
}

TEST(PlaceAim, DriftShiftsBackToTheReference) {
  const auto aim = place_aim(point_xy(.392, .205), point_xy(.40, .20), .03);
  EXPECT_FALSE(aim.new_reference);
  EXPECT_NEAR(aim.dx, .008, 1e-12);
  EXPECT_NEAR(aim.dy, -.005, 1e-12);
}

TEST(PlaceAim, CupMovedByHandResetsTheReference) {
  const auto aim = place_aim(point_xy(.37, .22), point_xy(.40, .20), .03); // 36 mm away.
  EXPECT_TRUE(aim.new_reference);
  EXPECT_EQ(aim.dx, 0);
  EXPECT_EQ(aim.dy, 0);
}

TEST(RefinementGeometry, TiltKeepsPositionYawAndRollAndIncreasesDownwardPitch) {
  for (double yaw : {-1.2, 0., .8}) {
    for (double roll : {-.3, 0., .3}) {
      geometry_msgs::msg::Pose pose;
      pose.position.x = .5;
      pose.position.y = .2;
      pose.position.z = 1.;
      tf2::Quaternion hand, axes;
      hand.setRPY(roll, 30 * M_PI / 180, yaw);
      axes.setRPY(0, -M_PI / 2, 0);
      pose.orientation = tf2::toMsg(hand * axes);
      auto target = tilt_tcp_target(pose, 5, 75);
      EXPECT_EQ(target.position, pose.position);
      EXPECT_NEAR(*tcp_pitch(target.orientation), 35 * M_PI / 180, 1e-9);
      EXPECT_NEAR(*tcp_yaw(target.orientation), yaw, 1e-9);
      EXPECT_NEAR(*tcp_roll(target.orientation), roll, 1e-9);
      EXPECT_NEAR(*tcp_pitch(tilt_tcp_target(pose, 11, 75).orientation),
          41 * M_PI / 180, 1e-9);
      EXPECT_THROW(tilt_tcp_target(pose, 5, 32), std::invalid_argument);
    }
  }
}

TEST_F(ApproachFixture, RefinementMissingOrOldInputNeverTilts) {
  config.refine_wait = .02;
  std::string reason;
  ASSERT_TRUE(refinement->start("left", "cup", reason, true));
  wrist(false, "NO_CANDIDATE: empty", .54, .1);
  refinement->tick();
  std::this_thread::sleep_for(25ms);
  refinement->tick();
  EXPECT_EQ(refinement->result().code, "WRIST_INPUT_MISSING");
  EXPECT_TRUE(executor.steps.empty());
}

TEST_F(ApproachFixture, RefinementWithoutObservationOpensInPlace) {
  config.refine_observe = false;
  tcp_for_refinement();
  std::string reason;
  ASSERT_TRUE(refinement->start("left", "cup", reason, false));
  refinement->tick();
  EXPECT_TRUE(refinement->result().sequence_completed) << refinement->result().detail;
  EXPECT_TRUE(executor.steps.empty()); // Preview never opens.
  ASSERT_TRUE(refinement->start("left", "cup", reason, true));
  for (int i = 0; i < 10 && refinement->running(); ++i) {
    feedback();
    complete();
    refinement->tick();
  }
  ASSERT_TRUE(refinement->result().sequence_completed) << refinement->result().detail;
  ASSERT_EQ(executor.steps.size(), 1u); // No wrist input, tilt, correction or lowering.
  EXPECT_EQ(executor.steps[0].name, "OPEN_GRIPPER");
  EXPECT_EQ(executor.steps[0].target, std::vector<double>{config.refine_gripper_open});
  EXPECT_TRUE(scene.scenes.empty());
}

TEST_F(ApproachFixture, CupCheckReleasesInPlaceNearTheBaseline) {
  start_cup_check("on");
  for (int i = 0; i < config.cup_check_frames && executor.steps.empty(); ++i) {
    feedback();
    // +-2 mm noise, one UNCLEAR: median (2, -6) mm, (1, -1) mm after the baseline.
    rim_check(i != 3, 2 + (i % 3 - 1) * 2.0, -6);
    refinement->tick();
  }
  ASSERT_EQ(executor.steps.size(), 1u) << refinement->result().detail;
  EXPECT_EQ(executor.steps[0].name, "OPEN_GRIPPER");
  EXPECT_EQ(refinement->result().detail.rfind("Cup check (on): RELEASE", 0), 0u);
  complete();
  feedback();
  refinement->tick();
  EXPECT_TRUE(refinement->result().sequence_completed) << refinement->result().detail;
  EXPECT_NE(refinement->result().detail.find("after the cup check"), std::string::npos);
  EXPECT_TRUE(scene.scenes.empty());
}

TEST_F(ApproachFixture, CupCheckReleasesWhenTheRimIsOccluded) {
  start_cup_check("on");
  int frames = 0;
  for (; frames < 2 * config.cup_check_frames && executor.steps.empty(); ++frames) {
    feedback();
    rim_check(frames < 2, 1, -5); // 2 FOUND, the rest UNCLEAR: the held cell hides the rim.
    refinement->tick();
  }
  EXPECT_EQ(frames, config.cup_check_frames); // UNCLEAR is never re-checked.
  ASSERT_EQ(executor.steps.size(), 1u) << refinement->result().detail;
  EXPECT_EQ(executor.steps[0].name, "OPEN_GRIPPER");
  EXPECT_EQ(refinement->result().detail,
      "Cup check (on): UNCLEAR occluded: found 2 absent 0 of 10: release");
  EXPECT_TRUE(scene.scenes.empty());
}

TEST_F(ApproachFixture, CupCheckReleasesWhenTheRecheckFindsTheCupInPlace) {
  start_cup_check("on");
  const int window = config.cup_check_frames;
  for (int i = 0; i < 2 * window && executor.steps.empty(); ++i) {
    feedback();
    // First window (20, 0) mm after the baseline, second (1, -1) mm.
    rim_check(true, i < window ? 21 : 2, i < window ? -5 : -6);
    refinement->tick();
  }
  ASSERT_EQ(executor.steps.size(), 1u) << refinement->result().detail;
  EXPECT_EQ(executor.steps[0].name, "OPEN_GRIPPER");
  const auto & detail = refinement->result().detail;
  EXPECT_EQ(detail.rfind("Cup check (on): first CORRECT", 0), 0u) << detail;
  EXPECT_NE(detail.find(", second RELEASE"), std::string::npos) << detail;
  EXPECT_NE(detail.find(": release"), std::string::npos) << detail;
  EXPECT_TRUE(scene.scenes.empty());
}

TEST_F(ApproachFixture, CupCheckCorrectsHorizontallyThenOpens) {
  start_cup_check("on");
  const int window = config.cup_check_frames;
  for (int i = 0; i < 2 * window && scene.scenes.empty(); ++i) {
    feedback();
    // (21, 0) then (19, 0) mm after the baseline: 2 mm apart, mean (20, 0) mm.
    rim_check(true, i < window ? 22 : 20, -5);
    refinement->tick();
    if (i == window - 1) { // One window never acts.
      EXPECT_TRUE(scene.scenes.empty());
      EXPECT_EQ(context->snapshot().phase, "CHECK_CUP_RIM");
      EXPECT_NE(refinement->result().detail.find("first: CORRECT"), std::string::npos)
          << refinement->result().detail;
    }
  }
  ASSERT_EQ(scene.scenes.size(), 1u) << refinement->result().detail;
  EXPECT_EQ(refinement->result().detail.rfind("Cup check (on): CORRECT mean", 0), 0u)
      << refinement->result().detail;
  const auto & cup = scene.scenes[0].world.collision_objects[0].primitive_poses[0].position;
  EXPECT_NEAR(cup.x, .56, 1e-9);
  EXPECT_NEAR(cup.y, 0, 1e-9);
  EXPECT_NEAR(cup.z, .84, 1e-9); // Saved BODY height; only xy moves.
  EXPECT_NEAR(refinement->estimated_cup_pose().pose.position.z, .9225, 1e-9);
  feedback();
  refinement->tick();
  ASSERT_EQ(executor.steps.size(), 1u) << refinement->result().detail;
  const auto & step = executor.steps[0];
  EXPECT_EQ(step.name, "CORRECT_TO_CUP_CENTER");
  EXPECT_NEAR(step.target[0], .52, 1e-9);
  EXPECT_NEAR(step.target[1], 0, 1e-9);
  EXPECT_NEAR(step.target[2], 1., 1e-9); // Horizontal only.
  complete();
  feedback();
  refinement->tick();
  ASSERT_EQ(executor.steps.size(), 2u);
  EXPECT_EQ(executor.steps[1].name, "OPEN_GRIPPER");
  complete();
  feedback();
  refinement->tick();
  EXPECT_TRUE(refinement->result().sequence_completed) << refinement->result().detail;
  EXPECT_NE(refinement->result().detail.find("correction"), std::string::npos);
}

TEST_F(ApproachFixture, CupCheckStopsWhenTheCupMovedOrIsNotFound) {
  for (const bool far : {true, false}) {
    start_cup_check("on");
    const int window = config.cup_check_frames;
    int frames = 0;
    for (; frames < 2 * window && refinement->running(); ++frames) {
      feedback();
      if (far) rim_check(true, 37, -5);                 // 36 mm after the baseline.
      else rim_check(frames % window < 5, 1, -5, true); // 5 FOUND, 5 ABSENT per window.
      refinement->tick();
    }
    EXPECT_EQ(frames, 2 * window) << far; // Both windows STOP.
    EXPECT_EQ(refinement->result().code, "CUP_MOVED") << far;
    const auto & detail = refinement->result().detail;
    EXPECT_NE(detail.find("STOP after recheck"), std::string::npos) << detail;
    EXPECT_NE(detail.find(far ? "moved too far" : "not found: found 5 absent 5 of 10"),
        std::string::npos) << detail;
    EXPECT_TRUE(executor.steps.empty());
    EXPECT_TRUE(scene.scenes.empty());
  }
}

TEST_F(ApproachFixture, CupCheckStopsWhenTheRecheckDisagrees) {
  // First (20, 0) mm; second (14, 0) mm (6 mm apart) or (36, 0) mm (too far).
  for (const double second : {15., 37.}) {
    start_cup_check("on");
    const int window = config.cup_check_frames;
    for (int i = 0; i < 2 * window && refinement->running(); ++i) {
      feedback();
      rim_check(true, i < window ? 21 : second, -5);
      refinement->tick();
    }
    EXPECT_EQ(refinement->result().code, "CUP_MOVED") << second;
    EXPECT_NE(refinement->result().detail.find(
                  second < 20 ? "corrections disagree by 6.0 mm" : "STOP after recheck"),
        std::string::npos) << refinement->result().detail;
    EXPECT_TRUE(executor.steps.empty());
    EXPECT_TRUE(scene.scenes.empty());
  }
}

TEST_F(ApproachFixture, CupCheckLogModeReleasesWhateverTheVerdict) {
  start_cup_check("log");
  const int window = config.cup_check_frames;
  int frames = 0;
  for (; frames < 2 * window && executor.steps.empty(); ++frames) {
    feedback();
    rim_check(true, 21, -5);
    refinement->tick();
    if (frames == window - 1) { // A first CORRECT is re-checked in log mode too.
      EXPECT_TRUE(executor.steps.empty());
      EXPECT_EQ(refinement->result().detail.rfind("Cup check (log) first: CORRECT", 0), 0u)
          << refinement->result().detail;
    }
  }
  EXPECT_EQ(frames, 2 * window);
  ASSERT_EQ(executor.steps.size(), 1u) << refinement->result().detail;
  EXPECT_EQ(executor.steps[0].name, "OPEN_GRIPPER");
  EXPECT_EQ(refinement->result().detail.rfind("Cup check (log): CORRECT", 0), 0u);
  EXPECT_TRUE(scene.scenes.empty());
}

TEST_F(ApproachFixture, CupCheckWithoutFramesNeverMoves) {
  config.cup_check_wait = .02;
  start_cup_check("on");
  std::this_thread::sleep_for(25ms);
  feedback();
  refinement->tick();
  EXPECT_EQ(refinement->result().code, "WRIST_INPUT_MISSING");
  EXPECT_TRUE(executor.steps.empty());
}

TEST_F(ApproachFixture, CupCheckWithoutSavedCupFails) {
  config.refine_observe = false;
  config.cup_check = "on";
  tcp_for_refinement();
  std::string reason;
  ASSERT_TRUE(refinement->start("left", "cup", reason, true));
  feedback();
  refinement->tick();
  EXPECT_EQ(refinement->result().code, "CUP_NOT_FOUND");
  EXPECT_TRUE(executor.steps.empty());
}

TEST_F(ApproachFixture, CupCheckPreviewJudgesWithoutMoving) {
  start_cup_check("on", false);
  for (int i = 0; i < 2 * config.cup_check_frames && refinement->running(); ++i) {
    rim_check(true, 21, -5); // Both windows (20, 0) mm.
    refinement->tick();
  }
  EXPECT_TRUE(refinement->result().sequence_completed) << refinement->result().detail;
  EXPECT_EQ(context->snapshot().phase, "CORRECTION_PREVIEW_READY");
  EXPECT_EQ(refinement->result().detail.rfind("Cup check (on): CORRECT", 0), 0u);
  EXPECT_TRUE(executor.steps.empty());
  EXPECT_TRUE(scene.scenes.empty());
}

TEST_F(ApproachFixture, RefinementWaitsForGripperBeforeTilting) {
  tcp_for_refinement();
  std::string reason;
  ASSERT_TRUE(refinement->start("left", "cup", reason, true));
  for (int i = 0; i < 3; ++i) {
    feedback(.8, .1);
    wrist(false);
    refinement->tick();
  }
  EXPECT_TRUE(executor.steps.empty());
  EXPECT_TRUE(refinement->running());
  EXPECT_NE(refinement->result().detail.find("Waiting for gripper"), std::string::npos);
  for (int i = 0; i < 3; ++i) {
    feedback();
    wrist(false);
    refinement->tick();
  }
  ASSERT_EQ(executor.steps.size(), 1u);
  EXPECT_EQ(executor.steps.front().name, "TILT_TO_OBSERVE");
}

TEST_F(ApproachFixture, CurrentLimitedGripperDoesNotAddRefinementSettleWait) {
  tcp_for_refinement();
  robot.require_passive_gripper_stationary = false;
  std::string reason;
  ASSERT_TRUE(refinement->start("left", "cup", reason, true));
  for (int i = 0; i < 3; ++i) {
    feedback(.8, .1);
    wrist(false);
    refinement->tick();
  }
  ASSERT_EQ(executor.steps.size(), 1u);
  EXPECT_EQ(executor.steps.front().name, "TILT_TO_OBSERVE");
}

TEST_F(ApproachFixture, RefinementGripperWaitIsBounded) {
  tcp_for_refinement();
  std::string reason;
  ASSERT_TRUE(refinement->start("left", "cup", reason, true));
  const auto started = Clock::now();
  while (refinement->running() && elapsed(started) < 2.5) {
    feedback(.8, .1);
    refinement->tick();
    std::this_thread::sleep_for(10ms);
  }
  EXPECT_EQ(refinement->result().code, "ROBOT_NOT_READY");
  EXPECT_FALSE(refinement->running());
  EXPECT_TRUE(executor.steps.empty());
}

TEST_F(ApproachFixture, RefinementWaitsForPositionWindowAfterGripperShift) {
  tcp_for_refinement();
  robot.gripper_stop_mode = "position_window";
  robot.gripper_stop_window = .03;
  robot.gripper_completion_window = .03;
  robot.gripper_stop_position_tolerance = .004;
  std::string reason;
  ASSERT_TRUE(refinement->start("left", "cup", reason, true));
  for (int i = 0; i < 6; ++i) {
    feedback(i % 2 ? .804602 : .8);
    wrist(false);
    refinement->tick();
    std::this_thread::sleep_for(8ms);
  }
  EXPECT_TRUE(executor.steps.empty());
  EXPECT_TRUE(refinement->running());
  EXPECT_NE(refinement->result().detail.find("not stationary"), std::string::npos);
  for (int i = 0; i < 12 && executor.steps.empty(); ++i) {
    feedback(.804602);
    wrist(false);
    refinement->tick();
    std::this_thread::sleep_for(8ms);
  }
  ASSERT_EQ(executor.steps.size(), 1u);
  EXPECT_EQ(executor.steps.front().name, "TILT_TO_OBSERVE");
}

TEST_F(ApproachFixture, RefinementCanCancelWhileWaitingForGripper) {
  tcp_for_refinement();
  std::string reason;
  ASSERT_TRUE(refinement->start("left", "cup", reason, true));
  feedback(.8, .1);
  refinement->tick();
  refinement->cancel();
  refinement->tick();
  EXPECT_EQ(refinement->result().state, "CANCELLED");
  EXPECT_TRUE(executor.steps.empty());
}

TEST_F(ApproachFixture, RefinementGripperWaitDoesNotHideStaleFeedback) {
  tcp_for_refinement();
  std::string reason;
  ASSERT_TRUE(refinement->start("left", "cup", reason, true));
  feedback(.8, .1);
  refinement->tick();
  robot.state_max_age = .001;
  std::this_thread::sleep_for(5ms);
  refinement->tick();
  EXPECT_EQ(refinement->result().code, "ROBOT_STATE_INVALID");
  EXPECT_TRUE(executor.steps.empty());
}

TEST_F(ApproachFixture, RefinementRepeatsUntilCeilingAndClampsLastIncrement) {
  tcp_for_refinement();
  config.refine_pitch_ceiling_deg = 12;
  std::string reason;
  ASSERT_TRUE(refinement->start("left", "cup", reason, true));
  for (int attempt = 0; attempt < 4; ++attempt) {
    for (int sample = 0; sample < 3; ++sample) {
      feedback();
      wrist(false);
      refinement->tick();
    }
    if (attempt < 3) {
      ASSERT_EQ(executor.steps.size(), size_t(attempt + 1));
      const auto & step = executor.steps.back();
      EXPECT_EQ(step.type, "linear");
      EXPECT_FALSE(step.position_only);
      EXPECT_NEAR(step.target[0], .5, 1e-8);
      EXPECT_NEAR(step.target[1], 0, 1e-8);
      EXPECT_NEAR(step.target[2], 1, 1e-8);
      geometry_msgs::msg::Quaternion q;
      q.x = step.target[3];
      q.y = step.target[4];
      q.z = step.target[5];
      q.w = step.target[6];
      EXPECT_NEAR(*tcp_pitch(q), std::min((attempt + 1) * 5, 12) * M_PI / 180, 1e-8);
      complete();
      refinement->tick();
    }
  }
  EXPECT_EQ(refinement->result().code, "PITCH_LIMIT");
  EXPECT_EQ(executor.steps.size(), 3u);
}

TEST_F(ApproachFixture, RefinementAmbiguousInputTiltsWithoutSelectingCandidate) {
  tcp_for_refinement();
  std::string reason;
  ASSERT_TRUE(refinement->start("left", "cup", reason, true));
  for (int i = 0; i < 3; ++i) {
    wrist(false, "RIM_UNCERTAIN: ambiguous cup candidates");
    refinement->tick();
  }
  ASSERT_EQ(executor.steps.size(), 1u);
  EXPECT_EQ(context->snapshot().phase, "TILT_TO_OBSERVE");
  refinement->cancel();
  refinement->tick();
  EXPECT_EQ(refinement->result().state, "CANCELLED");
  EXPECT_EQ(executor.steps.size(), 1u);
}

TEST_F(ApproachFixture, AdvancingStabilityKeepsAngleUntilRimConfirmed) {
  tcp_for_refinement();
  config.refine_view_wait = .01;
  std::string reason;
  ASSERT_TRUE(refinement->start("left", "cup", reason, true));
  wrist(false, "RIM_UNCERTAIN: ambiguous cup candidates");
  refinement->tick();
  wrist(false, "RIM_UNSTABLE: 1/3");
  refinement->tick();
  wrist(false, "RIM_UNSTABLE: 2/3");
  refinement->tick();
  EXPECT_TRUE(executor.steps.empty());
  std::this_thread::sleep_for(12ms);
  wrist(true); // Still lacks three stable observations in RobotContext.
  refinement->tick();
  EXPECT_TRUE(executor.steps.empty());
  for (int i = 0; i < 2; ++i) {
    wrist(true);
    refinement->tick();
  }
  ASSERT_EQ(scene.scenes.size(), 1u);
  refinement->tick();
  ASSERT_EQ(executor.steps.size(), 1u);
  EXPECT_EQ(executor.steps[0].name, "CORRECT_TO_CUP_CENTER");
}

TEST_F(ApproachFixture, TransformErrorsNeverTriggerTimedViewChange) {
  tcp_for_refinement();
  std::string reason;
  ASSERT_TRUE(refinement->start("left", "cup", reason, true));
  for (int i = 0; i < 5; ++i) {
    wrist(false, "TF_UNAVAILABLE");
    refinement->tick();
  }
  EXPECT_TRUE(executor.steps.empty());
}

TEST_F(ApproachFixture, RefinementPreviewNeverTiltsAndCeilingBlocksMotion) {
  tcp_for_refinement();
  std::string reason;
  ASSERT_TRUE(refinement->start("left", "cup", reason, false));
  for (int i = 0; i < 3; ++i) {
    wrist(false);
    refinement->tick();
  }
  EXPECT_FALSE(refinement->running());
  EXPECT_TRUE(executor.steps.empty());
  config.refine_pitch_ceiling_deg = 4;
  ASSERT_TRUE(refinement->start("left", "cup", reason, true));
  for (int i = 0; i < 3; ++i) {
    wrist(false);
    refinement->tick();
  }
  ASSERT_EQ(executor.steps.size(), 1u);
  complete();
  refinement->tick();
  for (int i = 0; i < 3; ++i) {
    wrist(false);
    refinement->tick();
  }
  EXPECT_EQ(refinement->result().code, "PITCH_LIMIT");
  EXPECT_EQ(executor.steps.size(), 1u);
}

TEST_F(ApproachFixture, StabilityProgressDoesNotResetOverallSearchDeadline) {
  tcp_for_refinement();
  config.refine_search_timeout = .02;
  std::string reason;
  ASSERT_TRUE(refinement->start("left", "cup", reason, true));
  wrist(false, "RIM_UNSTABLE: 1/3");
  refinement->tick();
  std::this_thread::sleep_for(25ms);
  wrist(false, "RIM_UNSTABLE: 2/3");
  refinement->tick();
  EXPECT_EQ(refinement->result().code, "RIM_SEARCH_TIMEOUT");
  EXPECT_FALSE(refinement->running());
  EXPECT_TRUE(executor.steps.empty());
}

TEST_F(ApproachFixture, RefinementStopsAfterReleaseWithoutWithdrawal) {
  tcp_for_refinement();
  std::string reason;
  ASSERT_TRUE(refinement->start("left", "cup", reason, true));
  for (int i = 0; i < 3; ++i) {
    wrist(true);
    refinement->tick();
  }
  ASSERT_EQ(scene.scenes.size(), 1u);
  EXPECT_NEAR(scene.scenes[0].world.collision_objects[0].primitive_poses[0].position.z,
      .9 - config.cup_height / 2,
      1e-9);
  refinement->tick();
  ASSERT_EQ(executor.steps.size(), 1u);
  const auto & step = executor.steps[0];
  EXPECT_EQ(step.type, "pose");
  EXPECT_NEAR(step.orientation_slack, 10 * M_PI / 180, 1e-9);
  EXPECT_DOUBLE_EQ(step.tcp_path_margin, .04);
  EXPECT_DOUBLE_EQ(step.planning_time, 3.0);
  ASSERT_TRUE(step.tcp_path_min_z);
  EXPECT_NEAR(*step.tcp_path_min_z, .915, 1e-9);
  EXPECT_NEAR(step.target[0], .54, 1e-9);
  EXPECT_NEAR(step.target[2], .97, 1e-9);
  EXPECT_NEAR(step.target[4], -std::sin(M_PI / 4), 1e-9);
  wrist(false); // Occlusion after target capture does not change this short correction.
  complete();
  refinement->tick();
  ASSERT_EQ(executor.steps.size(), 2u);
  EXPECT_EQ(executor.steps[1].type, "gripper");
  EXPECT_EQ(executor.steps[1].target[0], 0.0);
  complete();
  refinement->tick();
  EXPECT_TRUE(refinement->result().sequence_completed) << refinement->result().detail;
  EXPECT_EQ(executor.steps.size(), 2u);
}

TEST_F(ApproachFixture, SeventyFiveDegreeRimCanProduceCorrectionPreview) {
  tcp_for_refinement();
  std::string reason;
  ASSERT_TRUE(refinement->start("left", "cup", reason, false));
  for (int i = 0; i < 3; ++i) {
    wrist(true, "VALID_RIM", .54, 0, "left", 75.0 / 360.0);
    refinement->tick();
  }
  EXPECT_TRUE(refinement->result().sequence_completed) << refinement->result().detail;
  EXPECT_TRUE(executor.steps.empty());
}

TEST_F(ApproachFixture, BelowSeventyFiveDegreeRimCannotAuthorizeCorrection) {
  tcp_for_refinement();
  std::string reason;
  ASSERT_TRUE(refinement->start("left", "cup", reason, false));
  for (int i = 0; i < 3; ++i) {
    wrist(true, "VALID_RIM", .54, 0, "left", 74.0 / 360.0);
    refinement->tick();
  }
  EXPECT_FALSE(refinement->result().sequence_completed);
  EXPECT_TRUE(executor.steps.empty());
  EXPECT_TRUE(scene.scenes.empty());
}

TEST_F(ApproachFixture, WristStabilityAcceptsFourHundredMillisecondCadence) {
  const auto stamp = node->now();
  const auto received = Clock::now();
  for (const auto & source : {"head", "wrist_left"}) {
    msg::CupObservation input;
    input.header.frame_id = robot.planning_frame;
    input.source = source;
    input.cup_id = "cup";
    input.observation_type = std::string(source) == "head" ? 1 : 2;
    input.valid = true;
    input.body_position.z = .9;
    input.inner_radius = config.inner_radius;
    input.position_error = .009;
    input.confidence = .28;
    for (int i = 0; i < 3; ++i) {
      const double age = .8 - i * .4;
      input.header.stamp = stamp - rclcpp::Duration::from_seconds(age);
      ASSERT_TRUE(context->observe_cup(input, received -
          std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(age))));
    }
    const auto observation = context->cup_observation("cup", source);
    ASSERT_TRUE(observation);
    EXPECT_EQ(observation->stable_frames, std::string(source) == "head" ? 1 : 3);
  }
}

TEST_F(ApproachFixture, CorrectionPlanningFailuresAreBoundedAndKeepTarget) {
  tcp_for_refinement();
  std::string reason;
  ASSERT_TRUE(refinement->start("left", "cup", reason, true));
  for (int i = 0; i < 3; ++i) {
    wrist(true);
    refinement->tick();
  }
  refinement->tick();
  ASSERT_EQ(executor.steps.size(), 1u);
  const auto target = executor.steps.front().target;
  for (int i = 0; i < 3; ++i) {
    feedback();
    executor.current = {ExecutionState::Failed, "PLANNING_FAILED", "MoveIt error 99999"};
    refinement->tick();
    ASSERT_EQ(executor.steps.size(), size_t(std::min(i + 2, 3))) << refinement->result().detail;
    EXPECT_EQ(executor.steps.back().target, target);
  }
  EXPECT_EQ(executor.steps[1].planning_time, 5.0);
  EXPECT_EQ(executor.steps[1].tcp_path_margin, .04);
  EXPECT_EQ(executor.steps[2].tcp_path_margin, .06);
  EXPECT_EQ(refinement->result().code, "PLANNING_FAILED");
  EXPECT_FALSE(refinement->result().sequence_completed);
}

TEST_F(ApproachFixture, CorrectionPlanningFailureDoesNotRetryAfterJointMovement) {
  tcp_for_refinement();
  std::string reason;
  ASSERT_TRUE(refinement->start("left", "cup", reason, true));
  for (int i = 0; i < 3; ++i) {
    wrist(true);
    refinement->tick();
  }
  refinement->tick();
  ASSERT_EQ(executor.steps.size(), 1u);
  sensor_msgs::msg::JointState moved;
  moved.header.stamp = node->now();
  moved.name = {"left_joint"};
  moved.position = {.1};
  moved.velocity = {0};
  context->observe_joints(moved);
  executor.current = {ExecutionState::Failed, "PLANNING_FAILED", "MoveIt error 99999"};
  refinement->tick();
  EXPECT_EQ(executor.steps.size(), 1u);
  EXPECT_EQ(refinement->result().code, "ROBOT_MOVED");
}

TEST_F(ApproachFixture, CombinedCorrectionRejectsExcessiveLoweringBeforeStart) {
  tcp_for_refinement();
  config.refine_lower_distance = .09;
  std::string reason;
  EXPECT_FALSE(refinement->start("left", "cup", reason, true));
  EXPECT_FALSE(reason.empty());
  EXPECT_TRUE(executor.steps.empty());
  EXPECT_TRUE(scene.scenes.empty());
}

TEST_F(ApproachFixture, FailedOrCancelledCombinedCorrectionNeverOpensGripper) {
  for (bool cancel : {false, true}) {
    executor.steps.clear();
    tcp_for_refinement();
    std::string reason;
    ASSERT_TRUE(refinement->start("left", "cup", reason, true));
    for (int i = 0; i < 3; ++i) {
      wrist(true);
      refinement->tick();
    }
    refinement->tick();
    ASSERT_EQ(executor.steps.size(), 1u);
    if (cancel) {
      refinement->cancel();
    }
    executor.current = {
        cancel ? ExecutionState::Cancelled : ExecutionState::Failed, "TEST", "test"};
    refinement->tick();
    EXPECT_EQ(executor.steps.size(), 1u);
    EXPECT_FALSE(refinement->result().sequence_completed);
  }
}

TEST_F(ApproachFixture, RefinementPreviewAndCancellationNeverDispatchLateCommands) {
  tcp_for_refinement();
  std::string reason;
  ASSERT_TRUE(refinement->start("left", "cup", reason, false));
  for (int i = 0; i < 3; ++i) {
    wrist(true);
    refinement->tick();
  }
  EXPECT_TRUE(refinement->result().sequence_completed);
  EXPECT_TRUE(scene.scenes.empty());
  EXPECT_TRUE(executor.steps.empty());
  scene.finish = false;
  ASSERT_TRUE(refinement->start("left", "cup", reason, true));
  for (int i = 0; i < 3; ++i) {
    wrist(true);
    refinement->tick();
  }
  refinement->cancel();
  scene.finish = true;
  refinement->tick();
  EXPECT_EQ(refinement->result().state, "CANCELLED");
  EXPECT_TRUE(executor.steps.empty());
}

TEST_F(ApproachFixture, RefinementRejectsDistantTargetAndUnsupportedArm) {
  tcp_for_refinement();
  std::string reason;
  EXPECT_FALSE(refinement->start("right", "cup", reason, true));
  ASSERT_TRUE(refinement->start("left", "cup", reason, true));
  for (int i = 0; i < 3; ++i) {
    wrist(true, "", .8);
    refinement->tick();
  }
  EXPECT_EQ(refinement->result().code, "CORRECTION_TOO_FAR");
  EXPECT_TRUE(executor.steps.empty());
}

TEST_F(ApproachFixture, PreviewBothArmsNeverSendsSceneOrMotion) {
  config.offset_xy = {.03, -.04};
  executor.stationary = false;
  scene.pending = true;
  for (const std::string arm : {"left", "right"}) {
    std::string reason;
    ASSERT_TRUE(motion->start(arm, "cup", reason, false)) << reason;
    capture_initial();
    EXPECT_TRUE(motion->result().sequence_completed);
    EXPECT_FALSE(motion->at_observation_pose());
    EXPECT_NEAR(motion->approach_target().pose.position.x, .57, 1e-9);
    EXPECT_NEAR(motion->approach_target().pose.position.y, -.04, 1e-9);
    EXPECT_NEAR(motion->approach_target().pose.position.z, .84 + config.cup_height, 1e-9);
  }
  EXPECT_TRUE(executor.steps.empty());
  EXPECT_TRUE(scene.scenes.empty());
}

TEST_F(ApproachFixture, ReachesTargetOnceWithoutGripperOrAttachmentChanges) {
  ASSERT_TRUE(start("left"));
  advance("OBSERVATION_READY");
  EXPECT_TRUE(motion->at_observation_pose());
  EXPECT_TRUE(motion->result().sequence_completed);
  ASSERT_EQ(executor.steps.size(), 1u);
  EXPECT_EQ(executor.steps[0].type, "pose");
  EXPECT_TRUE(executor.steps[0].position_only);
  EXPECT_EQ(executor.steps[0].arm, "left");
  EXPECT_NEAR(executor.steps[0].target[2], .84 + config.cup_height, 1e-9);
  ASSERT_EQ(scene.scenes.size(), 1u);
  EXPECT_TRUE(scene.scenes[0].robot_state.attached_collision_objects.empty());
  for (int i = 0; i < 10; ++i) {
    motion->tick();
  }
  EXPECT_EQ(executor.steps.size(), 1u);
  std::string reason;
  EXPECT_TRUE(motion->is_ready_to_start("right", "cup", reason));
}

void add_right_return(Config & robot, ApproachConfig & config) {
  MotionSequence sequence;
  Step home;
  home.name = "giver_home";
  home.type = "joint";
  home.arm = "right";
  home.target = {1.0};
  sequence.steps = {home};
  robot.motion_sequences["right_return"] = sequence;
  config.other_arm_return_sequence = "right_return";
}

TEST_F(ApproachFixture, IndependentReturnMovesOnlyTheApproachArm) {
  add_right_return(robot, config);
  config.independent_return = true;
  ASSERT_TRUE(start("left"));
  advance("OBSERVATION_READY");
  EXPECT_EQ(executor.paired_calls, 0);
  ASSERT_EQ(executor.steps.size(), 1u);
  EXPECT_EQ(executor.steps[0].type, "pose");
  EXPECT_EQ(executor.steps[0].arm, "left");
}

TEST_F(ApproachFixture, PairedReturnStaysAvailableWhenIndependentReturnIsOff) {
  add_right_return(robot, config);
  config.independent_return = false;
  ASSERT_TRUE(start("left"));
  advance("OBSERVATION_READY");
  EXPECT_EQ(executor.paired_calls, 1);
  ASSERT_EQ(executor.steps.size(), 2u); // Paired refused: the return, then the approach.
  EXPECT_EQ(executor.steps[0].name, "giver_home");
  EXPECT_EQ(executor.steps[1].arm, "left");
}

TEST_F(ApproachFixture, FixedPoseIsOneFullPosePtpStepWithoutTcpConstraints) {
  config.fixed_pose = true;
  config.travel_acceleration = .12;
  config.forward_offset = .025;
  ASSERT_TRUE(start("left"));
  advance("OBSERVATION_READY");
  ASSERT_EQ(executor.steps.size(), 1u);
  const auto & step = executor.steps[0];
  EXPECT_EQ(step.type, "pose");
  EXPECT_FALSE(step.position_only);
  EXPECT_EQ(step.tcp_roll_limit, 0);
  EXPECT_EQ(step.tcp_pitch_limit, 0);
  EXPECT_EQ(step.tcp_pitch_min, 0);
  EXPECT_EQ(step.tcp_yaw_limit, 0);
  EXPECT_FALSE(step.tcp_pitch_downward_only);
  EXPECT_FALSE(step.tcp_yaw_inward_only);
  EXPECT_EQ(step.orientation_slack, 0);
  EXPECT_DOUBLE_EQ(step.velocity_scale, config.travel_scale);
  EXPECT_DOUBLE_EQ(step.acceleration_scale, config.travel_acceleration);
  EXPECT_EQ(step.timeout, 45);
  const auto q = approach_fixed_orientation(config, "left");
  EXPECT_NEAR(step.target[3], q.x, 1e-12);
  EXPECT_NEAR(step.target[4], q.y, 1e-12);
  EXPECT_NEAR(step.target[5], q.z, 1e-12);
  EXPECT_NEAR(step.target[6], q.w, 1e-12);
  EXPECT_NEAR(step.target[0], .54 + .025 * std::cos(M_PI / 4), 1e-9);
  EXPECT_NEAR(step.target[1], -.025 * std::sin(M_PI / 4), 1e-9);
}

TEST_F(ApproachFixture, FixedPosePreviewReportsTheFixedTarget) {
  config.fixed_pose = true;
  std::string reason;
  ASSERT_TRUE(motion->start("left", "cup", reason, false)) << reason;
  capture_initial();
  ASSERT_TRUE(motion->result().sequence_completed);
  const auto q = approach_fixed_orientation(config, "left");
  const auto & target = motion->approach_target().pose;
  EXPECT_NEAR(target.orientation.x, q.x, 1e-12);
  EXPECT_NEAR(target.orientation.y, q.y, 1e-12);
  EXPECT_NEAR(target.orientation.z, q.z, 1e-12);
  EXPECT_NEAR(target.orientation.w, q.w, 1e-12);
  EXPECT_TRUE(executor.steps.empty());
}

TEST_F(ApproachFixture, FixedPoseFailureBeforeMotionFallsBackToOmplOnce) {
  config.fixed_pose = true;
  ASSERT_TRUE(start("left"));
  advance("MOVE_TO_OBSERVE");
  ASSERT_EQ(executor.steps.size(), 1u);
  EXPECT_FALSE(executor.steps[0].position_only);
  executor.current = {ExecutionState::Failed, "PLANNING_FAILED", "no PTP plan"};
  feedback();
  motion->tick();
  ASSERT_EQ(executor.steps.size(), 2u);
  EXPECT_TRUE(executor.steps[1].position_only);
  EXPECT_EQ(executor.steps[1].name, "MOVE_TO_OBSERVE");
  EXPECT_NEAR(executor.steps[1].target[0], executor.steps[0].target[0], 1e-12); // Same position.
  EXPECT_NEAR(executor.steps[1].target[1], executor.steps[0].target[1], 1e-12);
  // A failure of the fallback itself ends the motion: only one fallback.
  executor.current = {ExecutionState::Failed, "PLANNING_FAILED", "no OMPL plan"};
  motion->tick();
  EXPECT_EQ(motion->result().state, "FAILED");
  EXPECT_NE(motion->result().detail.find("fixed PTP failed first"), std::string::npos);
  EXPECT_EQ(executor.steps.size(), 2u);
}

TEST_F(ApproachFixture, RecoveryApproachFixedPoseFailureNeverFallsBackToOmpl) {
  config.fixed_pose = true;
  ASSERT_TRUE(start("left"));
  motion->require_cup_after(Clock::now()); // As TaskManager after a cup recovery.
  advance("MOVE_TO_OBSERVE");
  ASSERT_EQ(executor.steps.size(), 1u);
  EXPECT_FALSE(executor.steps[0].position_only);
  executor.current = {ExecutionState::Failed, "PLANNING_FAILED", "MoveIt error -2"};
  feedback();
  motion->tick();
  EXPECT_FALSE(motion->running());
  EXPECT_EQ(motion->result().code, "RECOVERY_APPROACH_FAILED");
  EXPECT_NE(motion->result().detail.find("left_home_via"), std::string::npos)
      << motion->result().detail;
  EXPECT_NE(motion->result().detail.find("MoveIt error -2"), std::string::npos);
  EXPECT_EQ(executor.steps.size(), 1u); // No OMPL range goal planned.
  EXPECT_FALSE(motion->blocks_other_motion());
  EXPECT_FALSE(demo_can_retry("APPROACH_CUP", "RECOVERY_APPROACH_FAILED"));
}

TEST_F(ApproachFixture, FixedPoseFallbackCanReachTheObservationPose) {
  config.fixed_pose = true;
  ASSERT_TRUE(start("left"));
  advance("MOVE_TO_OBSERVE");
  executor.current = {ExecutionState::Failed, "PLANNING_FAILED", "no PTP plan"};
  feedback();
  motion->tick();
  advance("OBSERVATION_READY");
  EXPECT_TRUE(motion->result().sequence_completed);
  EXPECT_EQ(executor.steps.size(), 2u);
}

TEST_F(ApproachFixture, FixedPoseFailureAfterMotionDoesNotFallBack) {
  config.fixed_pose = true;
  ASSERT_TRUE(start("left"));
  advance("MOVE_TO_OBSERVE");
  arm_joint = .1; // The arm left its start before the failure.
  feedback();
  executor.current = {ExecutionState::Failed, "EXECUTION_FAILED", "aborted"};
  motion->tick();
  EXPECT_EQ(motion->result().state, "FAILED");
  EXPECT_EQ(motion->result().code, "EXECUTION_FAILED");
  EXPECT_EQ(executor.steps.size(), 1u);
}

TEST_F(ApproachFixture, FixedPoseUnconfirmedStopDoesNotFallBack) {
  config.fixed_pose = true;
  ASSERT_TRUE(start("left"));
  advance("MOVE_TO_OBSERVE");
  executor.current = {ExecutionState::StopUnconfirmed, "STOP_UNCONFIRMED", "unknown stop"};
  feedback();
  motion->tick();
  EXPECT_EQ(motion->result().code, "STOP_UNCONFIRMED");
  EXPECT_EQ(executor.steps.size(), 1u);
}

TEST_F(ApproachFixture, FixedPoseCancelledDuringPlanningDoesNotFallBack) {
  config.fixed_pose = true;
  ASSERT_TRUE(start("left"));
  advance("MOVE_TO_OBSERVE");
  motion->cancel();
  executor.current = {ExecutionState::Failed, "PLANNING_FAILED", "cancelled while planning"};
  feedback();
  motion->tick();
  EXPECT_FALSE(motion->running());
  EXPECT_EQ(executor.steps.size(), 1u);
}

TEST_F(ApproachFixture, FixedPoseOffKeepsTheOmplRangeGoalWithTheForwardOffset) {
  config.fixed_pose = false;
  config.forward_offset = .025;
  ASSERT_TRUE(start("left"));
  advance("OBSERVATION_READY");
  ASSERT_EQ(executor.steps.size(), 1u);
  EXPECT_TRUE(executor.steps[0].position_only);
  EXPECT_NEAR(executor.steps[0].target[6], 1, 1e-12); // Position placeholder orientation.
  EXPECT_NEAR(executor.steps[0].target[0], .54 + .025 * std::cos(M_PI / 4), 1e-9);
}

TEST_F(ApproachFixture, FixedPoseLeavesThePairedPathUnchanged) {
  add_right_return(robot, config);
  config.independent_return = false;
  config.fixed_pose = true;
  ASSERT_TRUE(start("left"));
  advance("OBSERVATION_READY");
  EXPECT_EQ(executor.paired_calls, 1);
  ASSERT_EQ(executor.steps.size(), 2u);
  EXPECT_TRUE(executor.steps[1].position_only);
}

// Cup view on: FIND_CUP saved the cup at (.54, 0, .84); the view PTP has run and VIEW_CUP waits.
class CupViewFixture : public ApproachFixture {
protected:
  void SetUp() override {
    ApproachFixture::SetUp();
    config.fixed_pose = true;
    config.cup_view = "on";
  }
  void start_view() {
    ASSERT_TRUE(start("left"));
    advance("VIEW_CUP");
    ASSERT_EQ(executor.steps.size(), 1u);
    EXPECT_EQ(executor.steps[0].name, "MOVE_TO_CUP_VIEW");
  }
  // One wrist_cup_init-like frame of the cup source, then one tick.
  void view_frame(bool valid, double x, double y, double z, const std::string & detail = "") {
    msg::CupObservation o;
    o.observation_type = msg::CupObservation::BODY;
    o.header.frame_id = robot.planning_frame;
    o.header.stamp = node->now();
    o.source = kCupSource;
    o.cup_id = "cup";
    o.valid = valid;
    o.detail = detail;
    o.body_position.x = x;
    o.body_position.y = y;
    o.body_position.z = z;
    o.inner_radius = config.inner_radius;
    o.position_error = .09;
    o.confidence = 1;
    context->observe_cup(o);
    std::this_thread::sleep_for(1ms);
    feedback();
    motion->tick();
  }
};

TEST_F(CupViewFixture, OneFrameMovesTheReleaseHorizontallyAndKeepsTheSavedRimHeight) {
  start_view();
  view_frame(true, .57, .02, .87, "VALID_VIEW: test"); // 36 mm away, rim 30 mm higher.
  EXPECT_NE(motion->result().detail.find("rim z kept"), std::string::npos) << motion->result().detail;
  advance("OBSERVATION_READY");
  ASSERT_EQ(executor.steps.size(), 2u);
  const auto & line = executor.steps[1];
  EXPECT_EQ(line.name, "MOVE_TO_OBSERVE");
  EXPECT_EQ(line.type, "linear");
  geometry_msgs::msg::Pose body; // Viewed xy, saved z.
  body.position.x = .57;
  body.position.y = .02;
  body.position.z = .84;
  body.orientation.w = 1;
  std::string reason;
  const auto expected = approach_tcp_target(body, config, "left", .09, reason);
  ASSERT_TRUE(expected) << reason;
  EXPECT_NEAR(line.target[0], expected->position.x, 1e-9);
  EXPECT_NEAR(line.target[1], expected->position.y, 1e-9);
  EXPECT_NEAR(line.target[2], expected->position.z, 1e-9);
  EXPECT_TRUE(motion->result().sequence_completed);
  EXPECT_NE(motion->result().detail.find("cup view: cup at (0.570, 0.020)"), std::string::npos)
      << motion->result().detail;
}

TEST_F(CupViewFixture, NoValidFrameFailsForTheRecoveryWithFrameCounts) {
  config.cup_view_wait = .5; // Slow Jetson runs: the three frames must land inside the wait.
  start_view();
  view_frame(false, .54, 0, .84, "RIM_UNCERTAIN: arc=90deg");
  view_frame(false, .54, 0, .84, "RIM_UNCERTAIN: arc=100deg");
  view_frame(false, .54, 0, .84, "RIM_UNSTABLE: 1/3");
  EXPECT_TRUE(motion->running());
  std::this_thread::sleep_for(550ms);
  feedback();
  motion->tick();
  EXPECT_FALSE(motion->running());
  EXPECT_EQ(motion->result().code, "CUP_VIEW_FAILED");
  EXPECT_NE(motion->result().detail.find("RIM_UNCERTAIN 2, RIM_UNSTABLE 1"), std::string::npos)
      << motion->result().detail;
  EXPECT_EQ(executor.steps.size(), 1u); // Nothing moved after the view.
  EXPECT_TRUE(demo_cup_recovery("APPROACH_CUP", "CUP_VIEW_FAILED", 0, 2));
  EXPECT_TRUE(demo_operator_only("APPROACH_CUP", "CUP_VIEW_FAILED"));
}

TEST_F(CupViewFixture, ACupBeyondTheMaxShiftFailsForTheRecovery) {
  start_view();
  view_frame(true, .54 + .2, 0, .84, "VALID_VIEW: test");
  EXPECT_EQ(motion->result().code, "CUP_VIEW_FAILED");
  EXPECT_NE(motion->result().detail.find("beyond cup_view_max_shift"), std::string::npos)
      << motion->result().detail;
  EXPECT_EQ(executor.steps.size(), 1u);
}

TEST_F(CupViewFixture, RecoveryApproachSkipsTheView) {
  ASSERT_TRUE(start("left"));
  motion->require_cup_after(Clock::now()); // As TaskManager after a cup recovery.
  advance("OBSERVATION_READY");
  ASSERT_EQ(executor.steps.size(), 1u);
  EXPECT_EQ(executor.steps[0].name, "MOVE_TO_OBSERVE");
}

TEST(ApproachGeometry, CupRecoveryViaNeedsValidLeftArmJointSteps) {
  Config robot;
  for (const std::string side : {"left", "right"}) {
    ArmConfig arm;
    arm.name = side;
    arm.joints = {side + "_joint"};
    robot.arms[side] = arm;
  }
  EXPECT_FALSE(left_joint_sequence_error(robot, kCupRecoverVia).empty()); // Missing.
  Step via;
  via.name = "left_home_via";
  via.type = "joint";
  via.arm = "left";
  via.target = {.5};
  auto & sequence = robot.motion_sequences[kCupRecoverVia];
  sequence.steps = {via};
  EXPECT_TRUE(left_joint_sequence_error(robot, kCupRecoverVia).empty());
  sequence.validation_error = "not configured";
  EXPECT_FALSE(left_joint_sequence_error(robot, kCupRecoverVia).empty());
  sequence.validation_error.clear();
  via.target = {.5, .1}; // Wrong joint count.
  sequence.steps = {via};
  EXPECT_FALSE(left_joint_sequence_error(robot, kCupRecoverVia).empty());
  via.target = {.5};
  via.arm = "right";
  sequence.steps = {via};
  EXPECT_FALSE(left_joint_sequence_error(robot, kCupRecoverVia).empty());
  via.arm = "left";
  Step open;
  open.name = "open";
  open.type = "gripper";
  open.arm = "left";
  open.target = {0.0};
  open.timeout = 5;
  sequence.steps = {via, open}; // A gripper step would release the held cell.
  EXPECT_FALSE(left_joint_sequence_error(robot, kCupRecoverVia).empty());
}

TEST_F(ApproachFixture, OutsideRollBandApproachesDirectlyWithoutAlignment) {
  config.tcp_pitch_min_deg = 20;
  config.tcp_pitch_limit_deg = 60;
  config.tcp_pitch_downward_only = true;
  config.tcp_roll_limit_deg = 60;
  config.tcp_yaw_inward_only = true;
  geometry_msgs::msg::TransformStamped tf;
  tf.header.frame_id = robot.planning_frame;
  tf.child_frame_id = robot.arms.at("left").tcp;
  tf.header.stamp = node->now();
  tf.transform.translation.x = .2;
  tf.transform.translation.z = 1.2;
  tf2::Quaternion roll, neutral;
  roll.setRPY(M_PI / 2, 0, 0);
  neutral.setRPY(0, -M_PI / 2, 0);
  tf.transform.rotation = tf2::toMsg(roll * neutral);
  broadcaster->sendTransform(tf);
  for (int i = 0; i < 20; ++i) {
    ros.spin_some();
    std::this_thread::sleep_for(2ms);
  }
  std::string reason;
  ASSERT_TRUE(context->pose_of(tf.child_frame_id));
  ASSERT_TRUE(motion->start("left", "cup", reason, true));
  advance("OBSERVATION_READY");
  ASSERT_TRUE(motion->result().sequence_completed) << motion->result().detail;
  ASSERT_EQ(executor.steps.size(), 1u);
  EXPECT_EQ(executor.steps[0].name, "MOVE_TO_OBSERVE");
  EXPECT_NEAR(executor.steps[0].tcp_roll_limit, M_PI / 3, 1e-9);
  EXPECT_TRUE(executor.steps[0].tcp_yaw_inward_only);
  EXPECT_NEAR(executor.steps[0].tcp_pitch_min, 20 * M_PI / 180, 1e-9);
  EXPECT_NEAR(executor.steps[0].tcp_pitch_limit, 60 * M_PI / 180, 1e-9);
  EXPECT_NEAR(executor.steps[0].target[2], .84 + config.cup_height, 1e-9);
}

TEST_F(ApproachFixture, ApproachRejectsStaleOrUncertainHeadWithoutCommands) {
  config.observation_timeout = .01;
  std::string reason;
  ASSERT_TRUE(motion->start("right", "cup", reason, false));
  observe("head", 0, true, .09, 3);
  config.max_age = .000001;
  std::this_thread::sleep_for(12ms);
  motion->tick();
  EXPECT_EQ(motion->result().code, "CUP_NOT_FOUND");
  config.max_age = .5;
  config.max_position_error = .08;
  ASSERT_TRUE(motion->start("right", "cup", reason, true));
  observe("head", 0, true, .09, 3);
  std::this_thread::sleep_for(12ms);
  motion->tick();
  EXPECT_EQ(motion->result().code, "CUP_NOT_FOUND");
  EXPECT_TRUE(scene.scenes.empty());
  EXPECT_TRUE(executor.steps.empty());
}

TEST_F(ApproachFixture, HeadCollectorUsesExactlyThreeNewFramesWithoutNestedWarmup) {
  ASSERT_TRUE(start());
  for (int i = 0; i < 3; ++i) {
    observe("head", .003 * i, true, .09, 1);
    motion->tick();
    if (i < 2) {
      EXPECT_TRUE(scene.scenes.empty());
    }
  }
  ASSERT_EQ(scene.scenes.size(), 1u);
  EXPECT_NEAR(motion->estimated_cup_pose().pose.position.x, .543, 1e-9);
  EXPECT_TRUE(executor.steps.empty()); // Scene acknowledgement still precedes motion.
}

TEST_F(ApproachFixture, HeadTrackIsCollectedBeforeRequestsAndSurvivesOcclusion) {
  HeadCupObserver collector(*context, config);
  geometry_msgs::msg::PoseStamped estimate;
  double uncertainty = 0;
  std::string reason;
  for (int i = 0; i < 4; ++i) {
    observe("head", .003 * i, true, .09, 1);
    EXPECT_EQ(collector.poll("cup", estimate, uncertainty, reason), i >= 2);
  }
  EXPECT_NEAR(estimate.pose.position.x, .546, 1e-9);
  const auto stamp = estimate.header.stamp;
  const auto saved = context->tracked_head_cup("cup", config.max_age, reason);
  ASSERT_TRUE(saved);
  observe("head", 0, false, .09, 1, "Cup occluded during handover");
  ASSERT_TRUE(collector.poll("cup", estimate, uncertainty, reason));
  EXPECT_EQ(estimate.header.stamp, stamp);
  EXPECT_NEAR(estimate.pose.position.x, .546, 1e-9);
  EXPECT_EQ(context->tracked_head_cup("cup", config.max_age, reason)->received, saved->received);
  ASSERT_TRUE(motion->start("left", "cup", reason, false));
  motion->tick();
  EXPECT_TRUE(motion->result().sequence_completed);
  EXPECT_NEAR(motion->approach_target().pose.position.x, .546, 1e-9);
  EXPECT_TRUE(scene.scenes.empty());
  EXPECT_TRUE(executor.steps.empty());
}

TEST_F(ApproachFixture, HeadTrackRetainsOldPositionUntilNewLocationIsConfirmed) {
  for (int i = 0; i < 3; ++i) observe("head");
  std::string reason;
  auto saved = context->tracked_head_cup("cup", config.max_age, reason);
  ASSERT_TRUE(saved);
  for (int i = 0; i < 3; ++i) {
    observe("head", .1);
    const auto current = context->tracked_head_cup("cup", config.max_age, reason);
    ASSERT_TRUE(current);
    EXPECT_NEAR(current->observation.body_position.x, i < 2 ? .54 : .64, 1e-9);
  }
  // Wrist RIM observations do not update the head BODY track.
  wrist(true, "VALID_RIM", .9);
  EXPECT_NEAR(context->tracked_head_cup("cup", config.max_age, reason)->observation.body_position.x,
      .64, 1e-9);
}

TEST_F(ApproachFixture, RepeatedReadsAndReplayCannotRefreshStoredHeadCup) {
  for (int i = 0; i < 3; ++i) observe("head");
  std::string reason;
  auto saved = context->tracked_head_cup("cup", config.max_age, reason);
  ASSERT_TRUE(saved);
  EXPECT_FALSE(context->observe_cup(saved->observation));
  const auto reread = context->tracked_head_cup("cup", config.max_age, reason);
  ASSERT_TRUE(reread);
  EXPECT_EQ(reread->received, saved->received);
  EXPECT_EQ(reread->observation.header.stamp, saved->observation.header.stamp);
  std::this_thread::sleep_for(2ms);
  EXPECT_FALSE(context->tracked_head_cup("cup", .000001, reason));
  EXPECT_NE(reason.find("expired"), std::string::npos);
}

TEST_F(ApproachFixture, InitialSamplesAreDistinctAndAveragedWithCappedSceneError) {
  ASSERT_TRUE(start());
  observe("head", -.006);
  motion->tick();
  for (int i = 0; i < 5; ++i) {
    motion->tick(); // Repeated reads of the same image must not fill the sample window.
  }
  EXPECT_TRUE(scene.scenes.empty());
  observe("head", .003);
  motion->tick();
  EXPECT_TRUE(scene.scenes.empty());
  observe("head", .006);
  motion->tick();
  ASSERT_EQ(scene.scenes.size(), 1u);
  EXPECT_NEAR(motion->approach_target().pose.position.x, .541, 1e-9);
  const auto & cup = scene.scenes[0].world.collision_objects[0];
  EXPECT_NEAR(cup.primitive_poses[0].position.x, .541, 1e-9);
  // The 0.097 m sample error is capped in the scene; the target still uses it.
  EXPECT_NEAR(cup.primitives[0].dimensions[1], config.scene_radius + config.scene_margin, 1e-9);
  EXPECT_TRUE(executor.steps.empty()); // Still awaiting scene acknowledgement.
}

TEST_F(ApproachFixture, InvalidSampleBetweenValidFramesDoesNotResetCollection) {
  ASSERT_TRUE(start());
  observe("head");
  motion->tick();
  observe("head", 0, false);
  motion->tick();
  for (int i = 0; i < 2; ++i) {
    observe("head");
    motion->tick();
  }
  EXPECT_EQ(scene.scenes.size(), 1u);
  EXPECT_TRUE(executor.steps.empty()); // Scene acknowledgement still precedes motion.
}

TEST_F(ApproachFixture, ShiftedSampleResetsCollectionAndTimeoutSendsNothing) {
  ASSERT_TRUE(start());
  for (int i = 0; i < 2; ++i) {
    observe("head");
    motion->tick();
  }
  observe("head", .05);
  motion->tick();
  EXPECT_TRUE(scene.scenes.empty());
  config.observation_timeout = .001;
  motion->tick();
  EXPECT_EQ(motion->result().code, "CUP_NOT_FOUND");
  EXPECT_TRUE(executor.steps.empty());
}

TEST_F(ApproachFixture, FrozenCupIgnoresShiftUncertaintyAndLossAfterCapture) {
  ASSERT_TRUE(start());
  capture_initial();
  const auto saved = motion->approach_target();
  scene.finish = false;
  observe("head", .04, true, .14);
  motion->tick();
  EXPECT_TRUE(executor.steps.empty());
  observe("head", 0, false, .09, 1, "Cup occluded by hand");
  scene.finish = true;
  motion->tick();
  ASSERT_EQ(executor.steps.size(), 1u);
  EXPECT_EQ(scene.scenes.size(), 1u);
  EXPECT_DOUBLE_EQ(executor.steps[0].target[0], saved.pose.position.x);
  EXPECT_DOUBLE_EQ(executor.steps[0].target[2], saved.pose.position.z);
  EXPECT_EQ(context->snapshot().phase, "MOVE_TO_OBSERVE");
  complete();
  motion->tick();
  EXPECT_TRUE(motion->at_observation_pose());
  EXPECT_TRUE(motion->result().sequence_completed);
  EXPECT_EQ(executor.steps.size(), 1u);
}

TEST_F(ApproachFixture, FrozenCupDoesNotRequireFreshCameraButRequiresRobotFeedback) {
  ASSERT_TRUE(start());
  capture_initial();
  config.max_age = .000001;
  motion->tick();
  ASSERT_EQ(executor.steps.size(), 1u);
  robot.state_max_age = .000001;
  motion->tick();
  EXPECT_FALSE(motion->result().sequence_completed);
  EXPECT_EQ(executor.current.code, "ROBOT_STATE_INVALID");
  EXPECT_FALSE(motion->at_observation_pose());
}

TEST_F(ApproachFixture, InvalidRobotFeedbackBeforeDispatchStillBlocksMotion) {
  ASSERT_TRUE(start());
  capture_initial();
  robot.state_max_age = .000001;
  motion->tick();
  EXPECT_TRUE(executor.steps.empty());
  EXPECT_EQ(motion->result().code, "ROBOT_NOT_READY");
}

TEST_F(ApproachFixture, NewRequestUsesLatestCupCollectedWhileIdle) {
  std::string reason;
  ASSERT_TRUE(motion->start("left", "cup", reason, false));
  capture_initial();
  const auto previous = motion->approach_target();
  for (int i = 0; i < 3; ++i) observe("head", .04);
  ASSERT_TRUE(motion->start("left", "cup", reason, false));
  motion->tick();
  EXPECT_TRUE(motion->result().sequence_completed);
  EXPECT_NEAR(motion->approach_target().pose.position.x, previous.pose.position.x + .04, 1e-9);
  EXPECT_TRUE(executor.steps.empty());
}

TEST_F(ApproachFixture, ApproachCancelDuringMotionDoesNotReleaseOrClaimArrival) {
  std::string reason;
  ASSERT_TRUE(motion->start("right", "cup", reason, true));
  capture_initial();
  motion->tick();
  ASSERT_EQ(executor.steps.size(), 1u);
  motion->cancel();
  motion->tick();
  EXPECT_EQ(motion->result().state, "CANCELLED");
  EXPECT_FALSE(motion->at_observation_pose());
  EXPECT_FALSE(motion->blocks_other_motion());
  EXPECT_EQ(executor.steps.size(), 1u);
}

TEST_F(ApproachFixture, FailedInitialSceneCannotDispatchMotion) {
  ASSERT_TRUE(start());
  capture_initial();
  ASSERT_EQ(scene.scenes.size(), 1u);
  scene.outcome = {ExecutionState::Failed, "SCENE_FAILED", "scene rejected"};
  motion->tick();
  EXPECT_EQ(motion->result().code, "SCENE_FAILED");
  EXPECT_TRUE(executor.steps.empty());
  EXPECT_FALSE(motion->blocks_other_motion());
}

TEST_F(ApproachFixture, RejectsUnknownObservationTypeAndBodyFromWrist) {
  msg::CupObservation observation;
  observation.header.frame_id = robot.planning_frame;
  observation.header.stamp = node->now();
  observation.source = "right";
  observation.cup_id = "cup";
  observation.valid = true;
  observation.inner_radius = .08;
  observation.confidence = 1;
  EXPECT_FALSE(context->observe_cup(observation));
  observation.observation_type = msg::CupObservation::BODY;
  EXPECT_FALSE(context->observe_cup(observation));
  EXPECT_FALSE(context->cup_observation("cup", "right"));
}

TEST_F(ApproachFixture, CancelPendingSceneCannotDispatchLateMotion) {
  scene.finish = false;
  ASSERT_TRUE(start());
  capture_initial();
  motion->cancel();
  motion->tick();
  EXPECT_TRUE(motion->running());
  scene.finish = true;
  motion->tick();
  EXPECT_FALSE(motion->running());
  EXPECT_FALSE(motion->blocks_other_motion());
  EXPECT_TRUE(executor.steps.empty());
}

TEST_F(ApproachFixture, SceneTimeoutBlocksOtherMotions) {
  ASSERT_TRUE(start());
  capture_initial();
  scene.outcome = {ExecutionState::StopUnconfirmed, "SCENE_UNCONFIRMED", "timeout"};
  motion->tick();
  EXPECT_TRUE(motion->blocks_other_motion());
  EXPECT_TRUE(executor.steps.empty());
}

TEST_F(ApproachFixture, ReplayCannotRefreshObservation) {
  observe("head");
  auto old = context->cup_observation("cup", "head");
  ASSERT_TRUE(old);
  EXPECT_FALSE(context->observe_cup(old->observation));
  EXPECT_EQ(context->cup_observation("cup", "head")->stable_frames, old->stable_frames);
}

TEST(PickGeometry, SideGraspUsesRimHeightAndHorizontalJawOrientation) {
  PickCupConfig c = test_pick_config();
  geometry_msgs::msg::Point rim;
  rim.x = .6;
  rim.y = .2;
  rim.z = 1.0;
  auto p = cup_grasp_pose(rim, .165, c, std::atan2(.2, .6));
  EXPECT_NEAR(p.position.z, .9, 1e-9);
  EXPECT_NEAR(p.position.x, .6 + .03 * std::cos(std::atan2(.2, .6)), 1e-9);
  EXPECT_NEAR(*tcp_pitch(p.orientation), 0, 1e-9);
  EXPECT_NEAR(*tcp_yaw(p.orientation), std::atan2(.2, .6), 1e-9);
  EXPECT_TRUE(c.validate(.165).empty());
  c.stand_off = .9;
  EXPECT_FALSE(c.validate(.165).empty());
}

TEST(PickGeometry, TiltedGraspKeepsPadsOnCupAxisAndJawsLevel) {
  PickCupConfig c = test_pick_config();
  c.approach_pitch_deg = 15;
  geometry_msgs::msg::Point rim;
  rim.x = .6;
  rim.y = .2;
  rim.z = 1.0;
  const double yaw = -.3, pitch = 15 * M_PI / 180;
  auto p = cup_grasp_pose(rim, .165, c, yaw);
  EXPECT_NEAR(*tcp_pitch(p.orientation), pitch, 1e-9);
  EXPECT_NEAR(*tcp_yaw(p.orientation), yaw, 1e-9);
  EXPECT_NEAR(*tcp_roll(p.orientation), 0, 1e-9); // Jaw axis stays horizontal.
  // Pad center = TCP - 3 cm along the tilted forward = cup axis at grasp height.
  tf2::Quaternion q;
  tf2::fromMsg(p.orientation, q);
  const auto forward = tf2::quatRotate(q, tf2::Vector3(0, 0, -1));
  EXPECT_NEAR(p.position.x - .03 * forward.x(), .6, 1e-9);
  EXPECT_NEAR(p.position.y - .03 * forward.y(), .2, 1e-9);
  EXPECT_NEAR(p.position.z - .03 * forward.z(), .9, 1e-9);
  EXPECT_TRUE(c.validate(.165).empty());
  c.approach_pitch_deg = 40;
  EXPECT_FALSE(c.validate(.165).empty());
}

TEST_F(ApproachFixture, PickPreviewNeverOpensGripperOrChangesScene) {
  tcp_for_refinement();
  shoulder_for_pick();
  PickCupConfig pc = test_pick_config();
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pick.start("left", "cup", reason, false));
  for (int i = 0; i < 10 && pick.running(); ++i) {
    observe("head");
    pick.tick();
  }
  EXPECT_TRUE(pick.result().sequence_completed) << pick.result().detail;
  EXPECT_TRUE(executor.steps.empty());
  EXPECT_TRUE(scene.scenes.empty());
}

TEST_F(ApproachFixture, PickHeadingIsFixedRegardlessOfStartPose) {
  PickCupConfig pc = test_pick_config();
  pc.approach_yaw_deg = -20;
  pc.approach_pitch_deg = 15;
  for (const double x : {.2, .8}) {
    tcp_for_refinement("left", x, x - .5);
    PickCupMotion pick(robot, config, pc, *context, executor, scene);
    std::string reason;
    ASSERT_TRUE(pick.start("left", "cup", reason, false));
    for (int i = 0; i < 10 && pick.running(); ++i) {
      observe("head");
      pick.tick();
    }
    ASSERT_TRUE(pick.result().sequence_completed) << pick.result().detail;
    const auto & q = pick.approach_target().pose.orientation;
    EXPECT_NEAR(*tcp_yaw(q), -20 * M_PI / 180, 1e-9);
    EXPECT_NEAR(*tcp_pitch(q), 15 * M_PI / 180, 1e-9);
  }
}

TEST_F(ApproachFixture, PickApproachStopsAfterOpenAndPregrasp) {
  tcp_for_refinement("left");
  initial_pose_at_zero();
  relaxed_pick_arrival = true;
  PickCupConfig pc = test_pick_config();
  pc.stop_at_pregrasp = true;
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pick.start("left", "cup", reason, true));
  for (int i = 0; i < 30 && pick.running(); ++i) {
    feedback(0);
    observe("head");
    complete();
    pick.tick();
  }
  ASSERT_TRUE(pick.result().sequence_completed) << pick.result().detail;
  ASSERT_EQ(executor.steps.size(), 2u);
  EXPECT_EQ(executor.steps[0].name, "PICK_OPEN");
  EXPECT_EQ(executor.steps[0].target, std::vector<double>{0.0});
  EXPECT_EQ(executor.steps[1].name, "PICK_PREGRASP");
  EXPECT_EQ(executor.steps[1].type, "pose");
  EXPECT_FALSE(executor.steps[1].position_only); // Full pose selects Pilz PTP.
  EXPECT_EQ(executor.steps[1].orientation_slack, 0);
  EXPECT_NEAR(pick.approach_target().pose.position.x, .45, 1e-8);
  EXPECT_NEAR(pick.approach_target().pose.position.z, .84 - .165 / 2 + .065, 1e-8);
  EXPECT_FALSE(pick.blocks_other_motion());
  for (int i = 0; i < 5; ++i) {
    pick.tick();
  }
  EXPECT_EQ(executor.steps.size(), 2u);
  for (const auto & update : scene.scenes) {
    EXPECT_TRUE(update.robot_state.attached_collision_objects.empty());
    for (const auto & row : update.allowed_collision_matrix.entry_values) {
      EXPECT_TRUE(std::none_of(row.enabled.begin(), row.enabled.end(), [](bool value) {
        return value;
      }));
    }
  }
}

TEST_F(ApproachFixture, PickInsertsClosesAttachesAndLifts) {
  tcp_for_refinement("left");
  initial_pose_at_zero();
  relaxed_pick_arrival = true;
  PickCupConfig pc = test_pick_config();
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pick.start("left", "cup", reason, true));
  for (int i = 0; i < 60 && pick.running(); ++i) {
    feedback(0);
    observe("head");
    complete();
    pick.tick();
  }
  ASSERT_TRUE(pick.result().sequence_completed) << pick.result().detail;
  EXPECT_EQ(context->snapshot().phase, "PICK_COMPLETE");
  ASSERT_EQ(executor.steps.size(), 5u);
  EXPECT_EQ(executor.steps[2].name, "PICK_INSERT");
  EXPECT_EQ(executor.steps[2].type, "linear");
  EXPECT_EQ(executor.steps[3].name, "PICK_CLOSE");
  EXPECT_TRUE(executor.steps[3].gripper_wait_only);
  EXPECT_EQ(executor.steps[3].target, std::vector<double>{pc.close_target});
  EXPECT_EQ(executor.steps[4].name, "PICK_LIFT");
  EXPECT_EQ(executor.steps[4].type, "pose"); // PTP endpoint: no LIN samples to violate limits.
  EXPECT_TRUE(executor.steps[4].endpoints_only); // Executed as a checked straight joint line.
  EXPECT_DOUBLE_EQ(executor.steps[4].tcp_line_tolerance, pc.insert_line_tolerance);
  EXPECT_DOUBLE_EQ(executor.steps[4].velocity_scale, pc.lift_speed);
  EXPECT_DOUBLE_EQ(executor.steps[4].acceleration_scale, pc.lift_acceleration);
  ASSERT_EQ(executor.continuous.size(), 1u);
  EXPECT_EQ(executor.continuous[0].size(), 1u);
  // Pads end insert_depth past the cup axis along the measured heading, at grasp height.
  const auto & insert = executor.steps[2].target;
  geometry_msgs::msg::Quaternion q;
  q.x = insert[3];
  q.y = insert[4];
  q.z = insert[5];
  q.w = insert[6];
  const double yaw = *tcp_yaw(q);
  EXPECT_GT(std::abs(yaw), 5 * M_PI / 180); // Relaxed arrival heading, not the planned 0.
  const double past_axis = pc.insert_depth - pc.tcp_forward_offset;
  EXPECT_NEAR(insert[0], .54 + past_axis * std::cos(yaw), 1e-6);
  EXPECT_NEAR(insert[1], past_axis * std::sin(yaw), 1e-6);
  EXPECT_NEAR(insert[2], .84 - .165 / 2 + pc.grasp_height, 1e-6);
  EXPECT_NEAR(executor.steps[4].target[2], insert[2] + pc.lift_height, 1e-6);
  for (size_t i = 3; i < 7; ++i) {
    EXPECT_NEAR(executor.steps[4].target[i], insert[i], 1e-9); // Lift keeps hand orientation.
  }
  ASSERT_EQ(scene.scenes.size(), 3u);
  const auto & contact = scene.scenes[1].allowed_collision_matrix;
  ASSERT_EQ(contact.entry_names[0], "demo_place_cup");
  for (size_t i = 1; i < contact.entry_names.size(); ++i) {
    EXPECT_EQ(contact.entry_names[i].rfind("gripper_l_rh_p12_rn_", 0), 0u);
    EXPECT_TRUE(contact.entry_values[0].enabled[i]);
    EXPECT_TRUE(contact.entry_values[i].enabled[0]);
  }
  EXPECT_TRUE(scene.scenes[1].robot_state.attached_collision_objects.empty());
  const auto & attached = scene.scenes[2].robot_state.attached_collision_objects;
  ASSERT_EQ(attached.size(), 1u);
  EXPECT_EQ(attached[0].object.id, "demo_place_cup");
  EXPECT_EQ(attached[0].link_name, robot.arms.at("left").tcp);
  EXPECT_TRUE(attached[0].object.primitives.empty());
  EXPECT_NE(std::find(attached[0].touch_links.begin(), attached[0].touch_links.end(),
                "gripper_l_rh_p12_rn_base"),
      attached[0].touch_links.end());
  EXPECT_TRUE(scene.scenes[2].world.collision_objects.empty());
  EXPECT_FALSE(pick.blocks_other_motion());
}

class PlaceFixture : public ApproachFixture {
protected:
  void run_pick(PickCupMotion & pick) {
    std::string reason;
    ASSERT_TRUE(pick.start("left", "cup", reason, true)) << reason;
    for (int i = 0; i < 60 && pick.running(); ++i) {
      feedback(0);
      observe("head");
      complete();
      pick.tick();
    }
    ASSERT_TRUE(pick.result().sequence_completed) << pick.result().detail;
  }
};

TEST_F(PlaceFixture, PlaceReversesTheRecordedPick) {
  tcp_for_refinement("left");
  initial_pose_at_zero();
  relaxed_pick_arrival = true;
  PickCupConfig pc = test_pick_config();
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  run_pick(pick);
  ASSERT_TRUE(pick.last_pick().has_value());
  const auto insert = executor.steps[2].target;
  const size_t steps = executor.steps.size(), scenes = scene.scenes.size();
  PlaceCupMotion place(robot, config, pc, *context, executor, scene, pick);
  std::string reason;
  EXPECT_FALSE(place.start("right", "cup", reason, true)); // The left hand picked the cup.
  ASSERT_TRUE(place.start("left", "cup", reason, true)) << reason;
  size_t steps_at_scene = 0;
  for (int i = 0; i < 60 && place.running(); ++i) {
    feedback(0);
    complete();
    place.tick();
    if (!steps_at_scene && scene.scenes.size() > scenes) {
      steps_at_scene = executor.steps.size() - steps;
    }
  }
  ASSERT_TRUE(place.result().sequence_completed) << place.result().detail;
  EXPECT_EQ(context->snapshot().phase, "PLACE_COMPLETE");
  ASSERT_EQ(executor.steps.size(), steps + 4);
  const auto & carry = executor.steps[steps];
  EXPECT_EQ(carry.name, "PLACE_CARRY");
  EXPECT_EQ(carry.type, "joint");
  EXPECT_EQ(carry.target, pick.last_pick()->lifted_joints);
  EXPECT_DOUBLE_EQ(carry.velocity_scale, pc.place_carry.velocity);
  EXPECT_DOUBLE_EQ(carry.acceleration_scale, pc.place_carry.acceleration);
  const auto & lower = executor.steps[steps + 1];
  EXPECT_EQ(lower.name, "PLACE_LOWER");
  EXPECT_EQ(lower.type, "linear");
  EXPECT_DOUBLE_EQ(lower.velocity_scale, pc.place_linear.velocity);
  EXPECT_DOUBLE_EQ(lower.acceleration_scale, pc.place_linear.acceleration);
  EXPECT_NEAR(lower.target[2], insert[2] + pc.place_clearance, 1e-6);
  for (size_t i : {0u, 1u, 3u, 4u, 5u, 6u}) {
    EXPECT_NEAR(lower.target[i], insert[i], 1e-6); // Same spot and hand orientation as the grasp.
  }
  EXPECT_EQ(executor.steps[steps + 2].name, "PLACE_OPEN");
  EXPECT_EQ(executor.steps[steps + 2].target, std::vector<double>{0.0});
  EXPECT_EQ(executor.steps[steps + 3].name, "PLACE_RETREAT");
  EXPECT_DOUBLE_EQ(executor.steps[steps + 3].velocity_scale, pc.place_linear.velocity);
  EXPECT_DOUBLE_EQ(executor.steps[steps + 3].acceleration_scale, pc.place_linear.acceleration);
  // The cup model leaves the hand only after the gripper opened.
  EXPECT_EQ(steps_at_scene, 3u);
  ASSERT_EQ(scene.scenes.size(), scenes + 2);
  const auto & placed = scene.scenes[scenes];
  ASSERT_EQ(placed.robot_state.attached_collision_objects.size(), 1u);
  EXPECT_EQ(placed.robot_state.attached_collision_objects[0].object.operation,
      placed.robot_state.attached_collision_objects[0].object.REMOVE);
  EXPECT_EQ(placed.robot_state.attached_collision_objects[0].link_name,
      robot.arms.at("left").tcp);
  const auto & acm = placed.allowed_collision_matrix;
  ASSERT_EQ(acm.entry_names[0], "demo_place_cup");
  EXPECT_NE(std::find(acm.entry_names.begin(), acm.entry_names.end(), "gripper_l_rh_p12_rn_base"),
      acm.entry_names.end());
  // After the retreat the same cup-hand pairs are checked again (left return beside the next pick).
  const auto & cleared = scene.scenes.back();
  EXPECT_TRUE(cleared.robot_state.attached_collision_objects.empty());
  ASSERT_EQ(cleared.allowed_collision_matrix.entry_names, acm.entry_names);
  for (const auto & row : cleared.allowed_collision_matrix.entry_values) {
    for (const bool allowed : row.enabled) EXPECT_FALSE(allowed);
  }
}

TEST_F(PlaceFixture, PlaceLowerFailureNeverOpensTheGripper) {
  tcp_for_refinement("left");
  initial_pose_at_zero();
  relaxed_pick_arrival = true;
  PickCupConfig pc = test_pick_config();
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  run_pick(pick);
  const size_t steps = executor.steps.size(), scenes = scene.scenes.size();
  PlaceCupMotion place(robot, config, pc, *context, executor, scene, pick);
  std::string reason;
  ASSERT_TRUE(place.start("left", "cup", reason, true)) << reason;
  for (int i = 0; i < 40 && place.running(); ++i) {
    feedback(0);
    if (executor.steps.size() == steps + 2 && executor.current.state == ExecutionState::Running) {
      executor.current = {ExecutionState::Failed, "PLANNING_FAILED", "table in the way"};
    } else {
      complete();
    }
    place.tick();
  }
  EXPECT_EQ(place.result().state, "FAILED");
  EXPECT_EQ(place.result().code, "PLANNING_FAILED");
  ASSERT_EQ(executor.steps.size(), steps + 2);
  EXPECT_EQ(executor.steps.back().name, "PLACE_LOWER");
  EXPECT_EQ(scene.scenes.size(), scenes); // The cup model stays in the hand.
}

TEST_F(PlaceFixture, PlaceNeedsARecordedPick) {
  PickCupConfig pc = test_pick_config();
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  PlaceCupMotion place(robot, config, pc, *context, executor, scene, pick);
  std::string reason;
  EXPECT_FALSE(place.start("left", "cup", reason, true));
  EXPECT_NE(reason.find("No recorded pick"), std::string::npos);
  EXPECT_TRUE(executor.steps.empty());
}

TEST_F(ApproachFixture, PickFallsBackToClearAndLowerWhenDirectPtpFailsBeforeMotion) {
  tcp_for_refinement("left");
  initial_pose_at_zero();
  PickCupConfig pc = test_pick_config();
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pick.start("left", "cup", reason, true));
  bool rejected = false;
  for (int i = 0; i < 80 && pick.running(); ++i) {
    feedback(0);
    observe("head");
    if (!rejected && !executor.steps.empty() && executor.steps.back().name == "PICK_PREGRASP" &&
        executor.current.state == ExecutionState::Running) {
      executor.current = {ExecutionState::Failed, "EXECUTION_FAILED", "MoveIt error -31"};
      rejected = true;
    } else {
      complete();
    }
    pick.tick();
  }
  ASSERT_TRUE(pick.result().sequence_completed) << pick.result().detail;
  ASSERT_EQ(executor.steps.size(), 7u);
  EXPECT_EQ(executor.steps[2].name, "PICK_CLEAR");
  EXPECT_EQ(executor.steps[2].type, "pose");
  EXPECT_EQ(executor.steps[3].name, "PICK_LOWER");
  EXPECT_EQ(executor.steps[3].type, "linear");
  EXPECT_EQ(executor.steps[4].name, "PICK_INSERT");
  // Clear waypoint sits straight above the pregrasp, clear_height above the rim.
  EXPECT_NEAR(executor.steps[2].target[0], executor.steps[1].target[0], 1e-9);
  EXPECT_NEAR(executor.steps[2].target[1], executor.steps[1].target[1], 1e-9);
  EXPECT_NEAR(executor.steps[2].target[2], .84 + .165 / 2 + pc.clear_height, 1e-9);
  EXPECT_EQ(executor.steps[3].target, executor.steps[1].target);
}

TEST_F(ApproachFixture, PickDoesNotFallBackAfterArmMoved) {
  tcp_for_refinement("left");
  initial_pose_at_zero();
  PickCupConfig pc = test_pick_config();
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pick.start("left", "cup", reason, true));
  for (int i = 0; i < 40 && pick.running(); ++i) {
    feedback(0);
    observe("head");
    if (!executor.steps.empty() && executor.steps.back().name == "PICK_PREGRASP" &&
        executor.current.state == ExecutionState::Running) {
      sensor_msgs::msg::JointState moved;
      moved.header.stamp = node->now();
      moved.name = {"left_joint", "left_grip", "right_joint", "right_grip"};
      moved.position = {.1, 0, 0, 0};
      moved.velocity = {0, 0, 0, 0};
      context->observe_joints(moved);
      executor.current = {ExecutionState::Failed, "EXECUTION_FAILED", "controller aborted"};
      pick.tick();
      break;
    }
    complete();
    pick.tick();
  }
  EXPECT_EQ(pick.result().state, "FAILED");
  EXPECT_EQ(executor.steps.back().name, "PICK_PREGRASP");
}

TEST_F(ApproachFixture, PickInsertFailureNeverClosesGripper) {
  tcp_for_refinement("left");
  initial_pose_at_zero();
  relaxed_pick_arrival = true;
  PickCupConfig pc = test_pick_config();
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pick.start("left", "cup", reason, true));
  for (int i = 0; i < 60 && pick.running(); ++i) {
    feedback(0);
    observe("head");
    if (!executor.steps.empty() && executor.steps.back().name == "PICK_INSERT" &&
        executor.current.state == ExecutionState::Running) {
      executor.current = {ExecutionState::Failed, "PLANNING_FAILED", "no LIN path"};
    } else {
      complete();
    }
    pick.tick();
  }
  EXPECT_EQ(pick.result().state, "FAILED");
  EXPECT_EQ(pick.result().code, "PLANNING_FAILED");
  ASSERT_EQ(executor.steps.size(), 3u);
  EXPECT_EQ(executor.steps.back().name, "PICK_INSERT");
  for (const auto & update : scene.scenes) {
    EXPECT_TRUE(update.robot_state.attached_collision_objects.empty());
  }
}

TEST_F(ApproachFixture, PickContinuousRunsPregraspAndInsertAsOnePath) {
  tcp_for_refinement("left");
  initial_pose_at_zero();
  PickCupConfig pc = test_pick_config();
  pc.continuous_insert = true;
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pick.start("left", "cup", reason, true));
  size_t scenes_at_start = 0;
  for (int i = 0; i < 60 && pick.running(); ++i) {
    feedback(0);
    observe("head");
    if (!scenes_at_start && !executor.continuous.empty()) scenes_at_start = scene.scenes.size();
    complete();
    pick.tick();
  }
  ASSERT_TRUE(pick.result().sequence_completed) << pick.result().detail;
  ASSERT_EQ(executor.continuous.size(), 2u); // The bundle, then the joint-line lift.
  EXPECT_EQ(executor.continuous[1].front().name, "PICK_LIFT");
  const auto & bundle = executor.continuous[0];
  ASSERT_EQ(bundle.size(), 2u);
  EXPECT_EQ(bundle[0].name, "PICK_PREGRASP");
  EXPECT_EQ(bundle[0].type, "pose");
  EXPECT_EQ(bundle[0].strict_objects, std::vector<std::string>{"demo_place_cup"});
  EXPECT_EQ(bundle[1].name, "PICK_INSERT");
  EXPECT_EQ(bundle[1].type, "linear");
  EXPECT_TRUE(bundle[1].strict_objects.empty());
  EXPECT_FALSE(bundle[0].endpoints_only);
  EXPECT_TRUE(bundle[1].endpoints_only); // Executed as a checked straight joint line.
  EXPECT_DOUBLE_EQ(bundle[1].tcp_line_tolerance, pc.insert_line_tolerance);
  EXPECT_DOUBLE_EQ(bundle[1].tcp_drop_tolerance, pc.insert_drop_tolerance);
  ASSERT_EQ(executor.steps.size(), 5u); // OPEN, bundle(PREGRASP, INSERT), CLOSE, LIFT
  EXPECT_EQ(executor.steps[0].name, "PICK_OPEN");
  EXPECT_EQ(executor.steps[3].name, "PICK_CLOSE");
  EXPECT_EQ(executor.steps[4].name, "PICK_LIFT");
  // Finger contact is allowed before the bundle is planned.
  ASSERT_EQ(scenes_at_start, 2u);
  const auto & contact = scene.scenes[1].allowed_collision_matrix;
  ASSERT_FALSE(contact.entry_values.empty());
  EXPECT_TRUE(contact.entry_values[0].enabled[1]);
  // Insert comes from the planned pregrasp heading, not a measured arrival.
  geometry_msgs::msg::Pose pregrasp;
  const auto & t = bundle[0].target;
  pregrasp.position.x = t[0];
  pregrasp.position.y = t[1];
  pregrasp.position.z = t[2];
  pregrasp.orientation.x = t[3];
  pregrasp.orientation.y = t[4];
  pregrasp.orientation.z = t[5];
  pregrasp.orientation.w = t[6];
  geometry_msgs::msg::Point rim;
  rim.x = .54;
  rim.z = .84 + config.cup_height / 2;
  const auto expected = cup_insert_pose(pregrasp, rim, config.cup_height, pc);
  ASSERT_TRUE(expected);
  EXPECT_NEAR(bundle[1].target[0], expected->position.x, 1e-9);
  EXPECT_NEAR(bundle[1].target[1], expected->position.y, 1e-9);
  EXPECT_NEAR(bundle[1].target[2], expected->position.z, 1e-9);
}

TEST_F(ApproachFixture, PickContinuousFallsBackToStepsWhenRejectedBeforeMotion) {
  tcp_for_refinement("left");
  initial_pose_at_zero();
  PickCupConfig pc = test_pick_config();
  pc.continuous_insert = true;
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pick.start("left", "cup", reason, true));
  bool rejected = false;
  size_t scenes_at_reject = 0;
  for (int i = 0; i < 80 && pick.running(); ++i) {
    feedback(0);
    observe("head");
    if (!rejected && executor.continuous.size() == 1 && executor.steps.size() == 3 &&
        executor.current.state == ExecutionState::Running) {
      executor.current = {ExecutionState::Failed, "PATH_PREPARATION_FAILED",
          "Smoothed path is in collision; gripper_l_rh_p12_rn_r2 / demo_place_cup"};
      rejected = true;
      scenes_at_reject = scene.scenes.size();
    } else {
      complete();
    }
    pick.tick();
  }
  ASSERT_TRUE(rejected);
  ASSERT_TRUE(pick.result().sequence_completed) << pick.result().detail;
  ASSERT_EQ(executor.steps.size(), 7u);
  EXPECT_EQ(executor.steps[3].name, "PICK_PREGRASP");
  EXPECT_EQ(executor.steps[3].type, "pose");
  EXPECT_TRUE(executor.steps[3].strict_objects.empty());
  EXPECT_EQ(executor.steps[4].name, "PICK_INSERT");
  EXPECT_EQ(executor.steps[5].name, "PICK_CLOSE");
  // The separate PTP runs only after cup/finger checks are restored.
  ASSERT_GT(scene.scenes.size(), scenes_at_reject);
  const auto & restored = scene.scenes[scenes_at_reject];
  EXPECT_FALSE(restored.world.collision_objects.empty());
  for (const auto & row : restored.allowed_collision_matrix.entry_values) {
    EXPECT_TRUE(std::none_of(row.enabled.begin(), row.enabled.end(), [](bool value) {
      return value;
    }));
  }
}

TEST_F(ApproachFixture, PickAwayFromTheInitialPoseIsRefusedBeforeOpening) {
  tcp_for_refinement("left");
  initial_pose_at_zero();
  arm_joint = .1; // Outside the initial pose tolerance.
  PickCupConfig pc = test_pick_config();
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pick.start("left", "cup", reason, true));
  const auto started = Clock::now();
  while (pick.running() && elapsed(started) < 3) {
    feedback(0);
    observe("head"); // A valid cup does not help.
    pick.tick();
  }
  EXPECT_EQ(pick.result().state, "FAILED");
  EXPECT_EQ(pick.result().code, "CUP_NOT_FOUND");
  EXPECT_NE(pick.result().detail.find("Not at the initial pose"), std::string::npos);
  EXPECT_TRUE(executor.steps.empty());
  EXPECT_TRUE(scene.scenes.empty());
}

TEST_F(PlaceFixture, RefusedPickKeepsThePlaceTarget) {
  tcp_for_refinement("left");
  initial_pose_at_zero();
  relaxed_pick_arrival = true;
  PickCupConfig pc = test_pick_config();
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  run_pick(pick);
  const size_t steps = executor.steps.size();
  arm_joint = .1; // Holding the cup, away from the initial pose.
  std::string reason;
  ASSERT_TRUE(pick.start("left", "cup", reason, true));
  const auto started = Clock::now();
  while (pick.running() && elapsed(started) < 3) {
    feedback(0);
    pick.tick();
  }
  EXPECT_EQ(pick.result().code, "CUP_NOT_FOUND");
  EXPECT_EQ(executor.steps.size(), steps); // The gripper stays closed.
  EXPECT_TRUE(pick.last_pick());
}

TEST_F(ApproachFixture, PickNeverUsesTheCupSavedBeforeItStarted) {
  tcp_for_refinement("left");
  initial_pose_at_zero();
  PickCupConfig pc = test_pick_config();
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  observe("head", 0, true, .09, 3); // Saved, then the cup is taken away.
  std::this_thread::sleep_for(5ms);
  std::string reason;
  ASSERT_TRUE(context->tracked_head_cup("cup", config.max_age, reason));
  ASSERT_TRUE(pick.start("left", "cup", reason, true));
  const auto started = Clock::now();
  while (pick.running() && elapsed(started) < 3) {
    feedback(0);
    complete();
    pick.tick();
    std::this_thread::sleep_for(5ms);
  }
  EXPECT_EQ(pick.result().code, "CUP_NOT_FOUND");
  EXPECT_NE(pick.result().detail.find("No new cup observation"), std::string::npos);
  ASSERT_EQ(executor.steps.size(), 1u); // Opened; the arm never moved.
  EXPECT_EQ(executor.steps[0].name, "PICK_OPEN");
  EXPECT_TRUE(scene.scenes.empty());
}

TEST_F(ApproachFixture, ApproachAfterCupRecoveryNeedsACupImageAfterTheArrival) {
  observe("head", 0, true, .09, 3); // Saved before the left arm went home.
  std::this_thread::sleep_for(5ms);
  std::string reason;
  ASSERT_TRUE(context->tracked_head_cup("cup", config.max_age, reason));
  feedback();
  ASSERT_TRUE(start());
  motion->require_cup_after(Clock::now());
  const auto started = Clock::now();
  while (motion->running() && elapsed(started) < 1) {
    feedback();
    motion->tick();
    std::this_thread::sleep_for(5ms);
  }
  EXPECT_EQ(motion->result().code, "CUP_NOT_FOUND");
  EXPECT_NE(motion->result().detail.find("No new cup observation"), std::string::npos)
      << motion->result().detail;
  EXPECT_TRUE(executor.steps.empty());
  // A new start clears the limit unless it is set again; new frames pass it.
  feedback();
  ASSERT_TRUE(start());
  motion->require_cup_after(Clock::now());
  observe("head", .01, true, .09, 3);
  feedback();
  motion->tick();
  EXPECT_NE(context->snapshot().phase, "FIND_CUP") << motion->result().detail;
}

TEST_F(ApproachFixture, PickUsesTheCupMeasuredAfterItStarted) {
  tcp_for_refinement("left");
  initial_pose_at_zero();
  PickCupConfig pc = test_pick_config();
  pc.stop_at_pregrasp = true;
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  observe("head", 0, true, .09, 3);
  std::this_thread::sleep_for(5ms);
  std::string reason;
  ASSERT_TRUE(pick.start("left", "cup", reason, true));
  for (int i = 0; i < 30 && pick.running(); ++i) {
    feedback(0);
    observe("head", .06); // Moved 6 cm before the arm arrived.
    complete();
    pick.tick();
  }
  ASSERT_TRUE(pick.result().sequence_completed) << pick.result().detail;
  EXPECT_NEAR(pick.estimated_cup_pose().pose.position.x, .60, 1e-9);
  ASSERT_FALSE(scene.scenes.empty());
  EXPECT_NEAR(scene.scenes[0].world.collision_objects[0].primitive_poses[0].position.x, .60, 1e-9);
}

TEST_F(ApproachFixture, PickGoesOnOneFreshFrameNearTheSavedCup) {
  tcp_for_refinement("left");
  initial_pose_at_zero();
  PickCupConfig pc = test_pick_config();
  pc.stop_at_pregrasp = true;
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  observe("head", 0, true, .09, 3);
  std::this_thread::sleep_for(1100ms); // Old samples cannot join a new 3-sample track.
  feedback(0);                         // Joint states went stale while sleeping.
  std::string reason;
  ASSERT_TRUE(pick.start("left", "cup", reason, true));
  for (int i = 0; i < 30 && pick.running(); ++i) {
    feedback(0);
    if (i == 1) observe(kCupSource, .004); // One frame after the start, 4 mm away.
    complete();
    pick.tick();
  }
  ASSERT_TRUE(pick.result().sequence_completed) << pick.result().detail;
  EXPECT_NEAR(pick.estimated_cup_pose().pose.position.x, .544, 1e-9);
}

TEST_F(ApproachFixture, PickWaitsForThreeFramesWhenTheCupMovedOver5mm) {
  tcp_for_refinement("left");
  initial_pose_at_zero();
  PickCupConfig pc = test_pick_config();
  pc.stop_at_pregrasp = true;
  config.observation_timeout = 2;
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  observe("head", 0, true, .09, 3);
  std::this_thread::sleep_for(1100ms);
  feedback(0);
  std::string reason;
  ASSERT_TRUE(pick.start("left", "cup", reason, true));
  for (int i = 0; i < 30 && pick.running(); ++i) {
    feedback(0);
    if (i == 1) observe(kCupSource, .006); // 6 mm away: one frame is not enough.
    complete();
    pick.tick();
  }
  ASSERT_TRUE(pick.running());
  EXPECT_TRUE(scene.scenes.empty());
  observe("head", .006, true, .09, 3); // The fixture's saved-cup track (source "head").
  for (int i = 0; i < 30 && pick.running(); ++i) {
    feedback(0);
    complete();
    pick.tick();
  }
  ASSERT_TRUE(pick.result().sequence_completed) << pick.result().detail;
  EXPECT_NEAR(pick.estimated_cup_pose().pose.position.x, .546, 1e-9);
}

std::vector<std::string> step_names(const Executor & executor) {
  std::vector<std::string> names;
  for (const auto & step : executor.steps) names.push_back(step.name);
  return names;
}

long closes(const Executor & executor) {
  const auto names = step_names(executor);
  return std::count(names.begin(), names.end(), "PICK_CLOSE");
}

TEST_F(ApproachFixture, PickOpenAngleAfterCloseRecoversBeforeAttach) {
  tcp_for_refinement("left");
  initial_pose_at_zero();
  PickCupConfig pc = test_pick_config();
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pick.start("left", "cup", reason, true));
  for (int i = 0; i < 60 && pick.running() &&
       pick.current_phase() != "PICK_RECOVER_OPEN"; ++i) {
    feedback(.8); // Nothing stopped the fingers.
    observe("head");
    complete();
    pick.tick();
  }
  EXPECT_EQ(pick.current_phase(), "PICK_RECOVER_OPEN") << pick.result().detail;
  const auto names = step_names(executor);
  EXPECT_EQ(std::count(names.begin(), names.end(), "PICK_CLOSE"), 1);
  EXPECT_EQ(names.back(), "PICK_RECOVER_OPEN");
  for (const auto & s : scene.scenes) {
    EXPECT_TRUE(s.robot_state.attached_collision_objects.empty()); // Never attached.
  }
}

TEST_F(ApproachFixture, PickEmptyGraspBacksOutGoesHomeAndGraspsAgain) {
  tcp_for_refinement("left");
  initial_pose_at_zero();
  PickCupConfig pc = test_pick_config();
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pick.start("left", "cup", reason, true));
  for (int i = 0; i < 150 && pick.running(); ++i) {
    feedback(closes(executor) <= 1 ? .8 : .33); // The first close finds no cup.
    observe("head");
    complete();
    pick.tick();
  }
  ASSERT_TRUE(pick.result().sequence_completed) << pick.result().detail;
  const auto names = step_names(executor);
  const auto at = [&](const std::string & name) {
    return std::find(names.begin(), names.end(), name) - names.begin();
  };
  ASSERT_LT(at("PICK_RECOVER_HOME"), static_cast<long>(names.size()));
  EXPECT_EQ(at("PICK_RECOVER_OPEN"), at("PICK_CLOSE") + 1);
  EXPECT_EQ(at("PICK_RECOVER_BACK"), at("PICK_RECOVER_OPEN") + 1);
  EXPECT_EQ(at("PICK_RECOVER_HOME"), at("PICK_RECOVER_BACK") + 1);
  EXPECT_EQ(std::count(names.begin(), names.end(), "PICK_CLOSE"), 2);
  const auto & back = executor.steps[at("PICK_RECOVER_BACK")];
  const auto & pregrasp = executor.steps[at("PICK_PREGRASP")];
  EXPECT_EQ(back.type, "linear");
  for (int k = 0; k < 3; ++k) EXPECT_NEAR(back.target[k], pregrasp.target[k], 1e-6);
  const auto & home = executor.steps[at("PICK_RECOVER_HOME")];
  EXPECT_EQ(home.type, "joint");
  EXPECT_EQ(home.target, std::vector<double>{0});
  EXPECT_DOUBLE_EQ(home.tolerance, .02);
  EXPECT_TRUE(pick.last_pick());
}

TEST_F(ApproachFixture, PickStopsWithCupGraspEmptyAfterThreeRegrasps) {
  tcp_for_refinement("left");
  initial_pose_at_zero();
  PickCupConfig pc = test_pick_config();
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pick.start("left", "cup", reason, true));
  for (int i = 0; i < 300 && pick.running(); ++i) {
    feedback(.8); // Every close finds no cup.
    observe("head");
    complete();
    pick.tick();
  }
  EXPECT_EQ(pick.result().state, "FAILED");
  EXPECT_EQ(pick.result().code, "CUP_GRASP_EMPTY");
  EXPECT_EQ(pick.result().detail.rfind("Grasp 4 empty: ", 0), 0u) << pick.result().detail;
  const auto names = step_names(executor);
  EXPECT_EQ(std::count(names.begin(), names.end(), "PICK_CLOSE"), 4);
  EXPECT_EQ(std::count(names.begin(), names.end(), "PICK_RECOVER_HOME"), 4);
  EXPECT_EQ(names.back(), "PICK_RECOVER_HOME");
  EXPECT_FALSE(pick.last_pick());
}

TEST_F(ApproachFixture, PickContinuousFallsBackWhenTheExecutorRefusesTheBundle) {
  tcp_for_refinement("left");
  executor.sequence_supported = false;
  initial_pose_at_zero();
  PickCupConfig pc = test_pick_config();
  pc.continuous_insert = true;
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pick.start("left", "cup", reason, true));
  for (int i = 0; i < 60 && pick.running(); ++i) {
    feedback(0);
    observe("head");
    complete();
    pick.tick();
  }
  ASSERT_TRUE(pick.result().sequence_completed) << pick.result().detail;
  EXPECT_TRUE(executor.continuous.empty());
  ASSERT_EQ(executor.steps.size(), 5u);
  EXPECT_EQ(executor.steps[1].name, "PICK_PREGRASP");
  EXPECT_EQ(executor.steps[2].name, "PICK_INSERT");
  EXPECT_EQ(executor.steps[4].name, "PICK_LIFT");
  EXPECT_EQ(executor.steps[4].type, "linear"); // Refused joint-line lift: Pilz LIN.
}

TEST_F(ApproachFixture, PickLiftFallsBackToLinWhenRejectedBeforeMotion) {
  tcp_for_refinement("left");
  initial_pose_at_zero();
  PickCupConfig pc = test_pick_config();
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pick.start("left", "cup", reason, true));
  bool rejected = false;
  for (int i = 0; i < 80 && pick.running(); ++i) {
    feedback(0);
    observe("head");
    if (!rejected && executor.steps.size() == 5 && executor.continuous.size() == 1 &&
        executor.current.state == ExecutionState::Running) {
      executor.current = {ExecutionState::Failed, "PATH_PREPARATION_FAILED",
          "PICK_LIFT: smoothed TCP leaves the straight line by up to 9.0 mm"};
      rejected = true;
    } else {
      complete();
    }
    pick.tick();
  }
  ASSERT_TRUE(rejected);
  ASSERT_TRUE(pick.result().sequence_completed) << pick.result().detail;
  ASSERT_EQ(executor.steps.size(), 6u);
  EXPECT_EQ(executor.steps[4].type, "pose");
  EXPECT_EQ(executor.steps[5].name, "PICK_LIFT");
  EXPECT_EQ(executor.steps[5].type, "linear");
  EXPECT_EQ(executor.steps[5].target, executor.steps[4].target); // Same lift end.
  EXPECT_DOUBLE_EQ(executor.steps[5].acceleration_scale, pc.insert_acceleration); // Old LIN.
}

TEST_F(ApproachFixture, PickLiftDoesNotFallBackAfterArmMoved) {
  tcp_for_refinement("left");
  initial_pose_at_zero();
  PickCupConfig pc = test_pick_config();
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pick.start("left", "cup", reason, true));
  for (int i = 0; i < 80 && pick.running(); ++i) {
    feedback(0);
    observe("head");
    if (executor.steps.size() == 5 && executor.continuous.size() == 1 &&
        executor.current.state == ExecutionState::Running) {
      sensor_msgs::msg::JointState moved;
      moved.header.stamp = node->now();
      moved.name = {"left_joint", "left_grip", "right_joint", "right_grip"};
      moved.position = {.1, 0, 0, 0};
      moved.velocity = {0, 0, 0, 0};
      context->observe_joints(moved);
      executor.current = {ExecutionState::Failed, "EXECUTION_FAILED", "controller aborted"};
      pick.tick();
      break;
    }
    complete();
    pick.tick();
  }
  EXPECT_EQ(pick.result().state, "FAILED");
  EXPECT_EQ(pick.result().code, "EXECUTION_FAILED");
  EXPECT_EQ(executor.steps.size(), 5u);
}

TEST_F(ApproachFixture, PickContinuousFailureAfterMotionNeverClosesGripper) {
  tcp_for_refinement("left");
  initial_pose_at_zero();
  PickCupConfig pc = test_pick_config();
  pc.continuous_insert = true;
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pick.start("left", "cup", reason, true));
  for (int i = 0; i < 60 && pick.running(); ++i) {
    feedback(0);
    observe("head");
    if (executor.continuous.size() == 1 && executor.steps.size() == 3 &&
        executor.current.state == ExecutionState::Running) {
      sensor_msgs::msg::JointState moved;
      moved.header.stamp = node->now();
      moved.name = {"left_joint", "left_grip", "right_joint", "right_grip"};
      moved.position = {.1, 0, 0, 0};
      moved.velocity = {0, 0, 0, 0};
      context->observe_joints(moved);
      executor.current = {ExecutionState::Failed, "EXECUTION_FAILED", "controller aborted"};
      pick.tick();
      break;
    }
    complete();
    pick.tick();
  }
  EXPECT_EQ(pick.result().state, "FAILED");
  EXPECT_EQ(pick.result().code, "EXECUTION_FAILED");
  EXPECT_EQ(executor.steps.size(), 3u);
  EXPECT_EQ(executor.steps.back().name, "PICK_INSERT");
}

// Demo blend: the handover's cup_ready + insert as CupHandoverMotion::continuous_steps gives them.
std::vector<Step> blend_handover_steps() {
  Step ready;
  ready.name = "cup_ready";
  ready.type = "dual_joint";
  ready.left_target = {.1};
  ready.right_target = {.3};
  ready.joint_line = true;
  ready.strict_objects = {"demo_place_cup"};
  Step insert = ready;
  insert.name = "cup_insert_joint";
  insert.arm = "right";
  insert.right_target = {.5};
  insert.endpoints_only = true;
  insert.strict_objects.clear();
  return {ready, insert};
}

// Right-hand/cup ACM rows of a contact scene: all allowed (true) or all checked (false).
bool right_contact(const moveit_msgs::msg::PlanningScene & s, bool allowed) {
  const auto & acm = s.allowed_collision_matrix;
  if (acm.entry_names.size() < 2 || acm.entry_names[0] != "demo_place_cup") return false;
  for (size_t i = 1; i < acm.entry_names.size(); ++i) {
    if (acm.entry_names[i].rfind("gripper_r_", 0) != 0 ||
        acm.entry_values[0].enabled[i] != allowed) {
      return false;
    }
  }
  return s.robot_state.attached_collision_objects.empty();
}

TEST_F(ApproachFixture, PickBlendAllowsReceiverContactThenRunsLiftAndHandoverAsOnePath) {
  tcp_for_refinement("left");
  initial_pose_at_zero();
  PickCupConfig pc = test_pick_config();
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  std::string reason;
  EXPECT_FALSE(pick.continue_into(blend_handover_steps(), "right")); // Only after start().
  ASSERT_TRUE(pick.start("left", "cup", reason, true));
  EXPECT_FALSE(pick.continue_into(blend_handover_steps(), "left")); // Not the picking hand.
  ASSERT_TRUE(pick.continue_into(blend_handover_steps(), "right"));
  executor.planned_lift = std::vector<double>{.07};
  for (int i = 0; i < 60 && pick.running(); ++i) {
    feedback(0);
    observe("head");
    complete();
    pick.tick();
  }
  ASSERT_TRUE(pick.result().sequence_completed) << pick.result().detail;
  EXPECT_TRUE(pick.continued_into_handover());
  EXPECT_EQ(context->snapshot().phase, "PICK_COMPLETE");
  ASSERT_EQ(executor.continuous.size(), 1u);
  const auto & path = executor.continuous[0];
  ASSERT_EQ(path.size(), 3u);
  EXPECT_EQ(path[0].name, "PICK_LIFT");
  EXPECT_EQ(path[0].type, "pose");
  EXPECT_TRUE(path[0].endpoints_only);  // Still a checked straight joint line...
  EXPECT_TRUE(path[0].exit_along_line); // ...left without stopping.
  EXPECT_DOUBLE_EQ(path[0].tcp_line_tolerance, pc.insert_line_tolerance);
  EXPECT_NEAR(path[0].target[2], executor.steps[2].target[2] + pc.lift_height, 1e-6);
  EXPECT_EQ(path[1].name, "cup_ready");
  EXPECT_EQ(path[1].strict_objects, (std::vector<std::string>{"demo_place_cup"}));
  EXPECT_EQ(path[2].name, "cup_insert_joint");
  // Scene, finger contact, attach (cup/table allowed), then receiver contact before the path.
  ASSERT_EQ(scene.scenes.size(), 4u);
  EXPECT_EQ(scene.scenes[2].robot_state.attached_collision_objects.size(), 1u);
  EXPECT_TRUE(right_contact(scene.scenes[3], true));
  ASSERT_TRUE(pick.last_pick());
  EXPECT_EQ(pick.last_pick()->lifted_joints, std::vector<double>{.07}); // Planned, not measured 0.
}

TEST_F(ApproachFixture, PickBlendWithoutThePlannedLiftEndFails) {
  tcp_for_refinement("left");
  initial_pose_at_zero();
  PickCupConfig pc = test_pick_config();
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pick.start("left", "cup", reason, true));
  ASSERT_TRUE(pick.continue_into(blend_handover_steps(), "right"));
  for (int i = 0; i < 60 && pick.running(); ++i) {
    feedback(0);
    observe("head");
    complete();
    pick.tick();
  }
  EXPECT_EQ(pick.result().state, "FAILED");
  EXPECT_EQ(pick.result().code, "PICK_RECORD_MISSING");
  EXPECT_FALSE(pick.continued_into_handover());
  EXPECT_FALSE(pick.last_pick()); // No guessed place target.
}

TEST_F(ApproachFixture, PickBlendRejectedBeforeMotionRevokesContactAndLiftsAlone) {
  tcp_for_refinement("left");
  initial_pose_at_zero();
  PickCupConfig pc = test_pick_config();
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pick.start("left", "cup", reason, true));
  ASSERT_TRUE(pick.continue_into(blend_handover_steps(), "right"));
  bool rejected = false;
  for (int i = 0; i < 80 && pick.running(); ++i) {
    feedback(0);
    observe("head");
    if (!rejected && executor.continuous.size() == 1 &&
        executor.current.state == ExecutionState::Running) {
      executor.current = {ExecutionState::Failed, "PATH_PREPARATION_FAILED", "cup_ready: collision"};
      rejected = true;
    } else {
      complete();
    }
    pick.tick();
  }
  ASSERT_TRUE(rejected);
  ASSERT_TRUE(pick.result().sequence_completed) << pick.result().detail;
  EXPECT_FALSE(pick.continued_into_handover());
  ASSERT_EQ(executor.continuous.size(), 2u);
  ASSERT_EQ(executor.continuous[1].size(), 1u); // The plain lift.
  EXPECT_EQ(executor.continuous[1][0].name, "PICK_LIFT");
  EXPECT_FALSE(executor.continuous[1][0].exit_along_line);
  ASSERT_EQ(scene.scenes.size(), 5u);
  EXPECT_TRUE(right_contact(scene.scenes[3], true));
  EXPECT_TRUE(right_contact(scene.scenes[4], false)); // Revoked before the plain lift.
  ASSERT_TRUE(pick.last_pick());
  EXPECT_EQ(pick.last_pick()->lifted_joints, std::vector<double>{0}); // Measured.
}

TEST_F(ApproachFixture, PickBlendNotStartedRevokesContactAndLiftsAlone) {
  tcp_for_refinement("left");
  initial_pose_at_zero();
  executor.sequence_supported = false; // Nothing starts: the plain lift then falls back to LIN.
  PickCupConfig pc = test_pick_config();
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pick.start("left", "cup", reason, true));
  ASSERT_TRUE(pick.continue_into(blend_handover_steps(), "right"));
  for (int i = 0; i < 80 && pick.running(); ++i) {
    feedback(0);
    observe("head");
    complete();
    pick.tick();
  }
  ASSERT_TRUE(pick.result().sequence_completed) << pick.result().detail;
  EXPECT_FALSE(pick.continued_into_handover());
  ASSERT_EQ(scene.scenes.size(), 5u);
  EXPECT_TRUE(right_contact(scene.scenes[4], false));
  EXPECT_EQ(executor.steps.back().name, "PICK_LIFT");
  EXPECT_EQ(executor.steps.back().type, "linear");
}

TEST_F(ApproachFixture, PickBlendFailureAfterMotionStopsWithoutFallback) {
  tcp_for_refinement("left");
  initial_pose_at_zero();
  PickCupConfig pc = test_pick_config();
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pick.start("left", "cup", reason, true));
  ASSERT_TRUE(pick.continue_into(blend_handover_steps(), "right"));
  for (int i = 0; i < 80 && pick.running(); ++i) {
    feedback(0);
    observe("head");
    if (executor.continuous.size() == 1 && executor.current.state == ExecutionState::Running) {
      arm_joint = .1; // The right arm left its start.
      feedback(0);
      executor.current = {ExecutionState::Failed, "EXECUTION_FAILED", "controller aborted"};
      pick.tick();
      break;
    }
    complete();
    pick.tick();
  }
  EXPECT_EQ(pick.result().state, "FAILED");
  EXPECT_EQ(pick.result().code, "EXECUTION_FAILED");
  EXPECT_FALSE(pick.continued_into_handover());
  EXPECT_EQ(executor.continuous.size(), 1u);
  EXPECT_EQ(scene.scenes.size(), 4u); // No revoke and no lift after motion.
}

TEST(PickGeometry, InsertKeepsMeasuredOrientationAndGraspHeight) {
  PickCupConfig c = test_pick_config();
  geometry_msgs::msg::Pose pregrasp;
  tf2::Quaternion hand, axes;
  hand.setRPY(.05, .08, .3);
  axes.setRPY(0, -M_PI / 2, 0);
  pregrasp.orientation = tf2::toMsg(hand * axes);
  geometry_msgs::msg::Point rim;
  rim.x = .6;
  rim.y = .2;
  rim.z = 1.0;
  const auto p = cup_insert_pose(pregrasp, rim, .165, c);
  ASSERT_TRUE(p);
  const double yaw = *tcp_yaw(pregrasp.orientation);
  EXPECT_NEAR(p->position.x, .6 + (.03 + c.insert_depth) * std::cos(yaw), 1e-9);
  EXPECT_NEAR(p->position.y, .2 + (.03 + c.insert_depth) * std::sin(yaw), 1e-9);
  EXPECT_NEAR(p->position.z, .9, 1e-9);
  EXPECT_EQ(p->orientation, pregrasp.orientation);
  pregrasp.orientation = geometry_msgs::msg::Quaternion{};
  EXPECT_FALSE(cup_insert_pose(pregrasp, rim, .165, c));
  EXPECT_TRUE(c.validate(.165).empty());
  c.lift_height = .5;
  EXPECT_FALSE(c.validate(.165).empty());
  c.lift_height = .08;
  c.close_target = 1.5;
  EXPECT_FALSE(c.validate(.165).empty());
  c.close_target = .8;
  c.insert_depth = .05;
  EXPECT_FALSE(c.validate(.165).empty());
  c.insert_depth = .02;
  ASSERT_TRUE(c.validate(.165).empty());
  c.speed = .75;
  EXPECT_FALSE(c.validate(.165).empty());
  c.speed = .2;
  c.acceleration = 1.1;
  EXPECT_FALSE(c.validate(.165).empty());
  c.acceleration = .4;
  for (double scale : {0., 1.1, std::numeric_limits<double>::quiet_NaN()}) {
    c.lift_acceleration = scale;
    EXPECT_FALSE(c.validate(.165).empty()) << scale;
    c.lift_acceleration = .4;
    c.lift_speed = scale;
    EXPECT_FALSE(c.validate(.165).empty()) << scale;
    c.lift_speed = .3;
  }
}

namespace {
Step taught(const std::string & name, const std::string & type, const std::string & arm,
    std::vector<double> target) {
  Step s;
  s.name = name;
  s.type = type;
  s.arm = arm;
  s.target = std::move(target);
  s.timeout = 30;
  s.frame = "base_link";
  return s;
}
} // namespace

class CupHandoverFixture : public ApproachFixture {
protected:
  void SetUp() override {
    ApproachFixture::SetUp();
    const std::vector<double> pose = {.38, -.12, .95, 0, 0, 0, 1};
    MotionSequence transfer, grasp;
    transfer.steps = {taught("cup_ready", "joint", "left", {.1})};
    grasp.steps = {taught("cup_insert", "linear", "right", pose),
        taught("receiver_close", "gripper", "right", {.8})};
    grasp.steps[1].duration = 1;
    grasp.steps[1].gripper_wait_only = true;
    MotionSequence release;
    release.steps = {taught("giver_release", "gripper", "left", {0.}),
        taught("cup_retreat", "linear", "left", {.38, .12, .95, 0, 0, 0, 1})};
    release.steps[0].duration = 1;
    robot.motion_sequences["cup_left_to_right"] = transfer;
    robot.motion_sequences["cup_left_to_right_grasp"] = grasp;
    robot.motion_sequences["cup_left_to_right_release"] = release;
  }

  void run(CupHandoverMotion & handover, size_t failing_after = 99) {
    size_t seen = 0;
    for (int i = 0; i < 80 && handover.running(); ++i) {
      feedback();
      if (executor.steps.size() >= failing_after &&
          executor.current.state == ExecutionState::Running) {
        executor.current = {ExecutionState::Failed, "PLANNING_FAILED", "no path"};
      } else {
        complete();
      }
      handover.tick();
      while (seen < scene.scenes.size()) {
        steps_at_scene.push_back(executor.steps.size());
        ++seen;
      }
    }
  }

  std::vector<size_t> steps_at_scene;
};

TEST_F(CupHandoverFixture, TransfersCupModelBetweenCloseAndRelease) {
  CupHandoverMotion handover(robot, config, *context, executor, scene, "left");
  std::string reason;
  ASSERT_TRUE(handover.start("left", "cup", reason, true)) << reason;
  run(handover);
  ASSERT_TRUE(handover.result().sequence_completed) << handover.result().detail;
  EXPECT_EQ(context->snapshot().phase, "CUP_HANDOVER_COMPLETE");
  ASSERT_EQ(executor.steps.size(), 5u);
  const std::vector<std::string> expected = {
      "cup_ready", "cup_insert", "receiver_close", "giver_release", "cup_retreat"};
  for (size_t i = 0; i < expected.size(); ++i) {
    EXPECT_EQ(executor.steps[i].name, expected[i]);
  }
  // Contact is allowed only after the transfer move and before the insert; detach and attach
  // follow the receiver's close.
  ASSERT_EQ(scene.scenes.size(), 3u);
  EXPECT_EQ(steps_at_scene, (std::vector<size_t>{1, 3, 3}));
  const auto & contact = scene.scenes[0].allowed_collision_matrix;
  ASSERT_EQ(contact.entry_names[0], "demo_place_cup");
  for (size_t i = 1; i < contact.entry_names.size(); ++i) {
    EXPECT_EQ(contact.entry_names[i].rfind("gripper_r_rh_p12_rn_", 0), 0u);
    EXPECT_TRUE(contact.entry_values[0].enabled[i]);
  }
  EXPECT_NE(std::find(contact.entry_names.begin(), contact.entry_names.end(),
                "gripper_r_rh_p12_rn_base"),
      contact.entry_names.end()); // The wide cup model also touches the palm at a deep grasp.
  const auto & detach = scene.scenes[1].robot_state.attached_collision_objects;
  ASSERT_EQ(detach.size(), 1u);
  EXPECT_EQ(detach[0].object.operation, detach[0].object.REMOVE);
  EXPECT_EQ(detach[0].link_name, robot.arms.at("left").tcp);
  const auto & attach = scene.scenes[2].robot_state.attached_collision_objects;
  ASSERT_EQ(attach.size(), 1u);
  EXPECT_EQ(attach[0].object.id, "demo_place_cup");
  EXPECT_EQ(attach[0].link_name, robot.arms.at("right").tcp);
  EXPECT_TRUE(attach[0].object.primitives.empty());
  // The giver's fingers may still touch the cup while it lets go.
  const auto & acm = scene.scenes[2].allowed_collision_matrix;
  ASSERT_EQ(acm.entry_names[0], "demo_place_cup");
  for (size_t i = 1; i < acm.entry_names.size(); ++i) {
    EXPECT_EQ(acm.entry_names[i].rfind("gripper_l_rh_p12_rn_", 0), 0u);
    EXPECT_TRUE(acm.entry_values[0].enabled[i]);
  }
}

TEST_F(CupHandoverFixture, PreviewNeverMovesAndReportsInsertPose) {
  CupHandoverMotion handover(robot, config, *context, executor, scene, "left");
  std::string reason;
  ASSERT_TRUE(handover.start("left", "cup", reason, false)) << reason;
  handover.tick();
  EXPECT_TRUE(handover.result().sequence_completed) << handover.result().detail;
  EXPECT_TRUE(executor.steps.empty());
  EXPECT_TRUE(scene.scenes.empty());
  EXPECT_NEAR(handover.approach_target().pose.position.y, -.12, 1e-9);
}

TEST_F(CupHandoverFixture, InsertFailureNeverClosesOrMovesTheCupModel) {
  CupHandoverMotion handover(robot, config, *context, executor, scene, "left");
  std::string reason;
  ASSERT_TRUE(handover.start("left", "cup", reason, true)) << reason;
  run(handover, 2);
  EXPECT_EQ(handover.result().state, "FAILED");
  EXPECT_EQ(handover.result().code, "PLANNING_FAILED");
  ASSERT_EQ(executor.steps.size(), 2u);
  EXPECT_EQ(executor.steps.back().name, "cup_insert");
  ASSERT_EQ(scene.scenes.size(), 1u); // Only the contact allowance; the cup stays on the giver.
  EXPECT_TRUE(scene.scenes[0].robot_state.attached_collision_objects.empty());
}

TEST_F(CupHandoverFixture, RejectsWrongGiverAndUnconfiguredSequences) {
  CupHandoverMotion handover(robot, config, *context, executor, scene, "left");
  std::string reason;
  EXPECT_FALSE(handover.start("right", "cup", reason, true));
  robot.motion_sequences.erase("cup_left_to_right_release");
  EXPECT_FALSE(handover.start("left", "cup", reason, true));
  EXPECT_NE(reason.find("cup_left_to_right_release"), std::string::npos);
  EXPECT_TRUE(executor.steps.empty());
}

TEST_F(CupHandoverFixture, CancelDuringSceneSwapStillAttachesBeforeStopping) {
  CupHandoverMotion handover(robot, config, *context, executor, scene, "left");
  std::string reason;
  ASSERT_TRUE(handover.start("left", "cup", reason, true)) << reason;
  for (int i = 0; i < 60 && scene.scenes.size() < 2; ++i) {
    scene.finish = scene.scenes.size() != 2; // Contact completes; the detach stays pending.
    feedback();
    complete();
    handover.tick();
  }
  ASSERT_EQ(scene.scenes.size(), 2u); // Detach is pending.
  handover.cancel();
  scene.finish = true;
  for (int i = 0; i < 10 && handover.running(); ++i) {
    feedback();
    handover.tick();
  }
  EXPECT_EQ(handover.result().state, "CANCELLED");
  ASSERT_EQ(scene.scenes.size(), 3u); // Attach still ran.
  EXPECT_EQ(scene.scenes[2].robot_state.attached_collision_objects[0].link_name,
      robot.arms.at("right").tcp);
  EXPECT_EQ(executor.steps.size(), 3u); // The giver never opened.
}


class B3HandoverFixture : public CupHandoverFixture {
protected:
  void SetUp() override {
    CupHandoverFixture::SetUp();
    robot.smooth_motion = true;
    Step via = taught("cup_ready_via", "dual_joint", "", {});
    via.left_target = {.1};
    via.right_target = {.2};
    via.velocity_scale = via.acceleration_scale = .3;
    via.pipeline = "ompl";
    via.planner = "RRTConnectkConfigDefault";
    via.tolerance = .05;
    via.planning_tolerance = .0005;
    via.blend_with_next = true;
    Step ready = via;
    ready.name = "cup_ready";
    ready.right_target = {.3};
    ready.tolerance = M_PI / 180;
    ready.blend_with_next = false;
    ready.hold_arm = "left";
    ready.hold_tolerance = .001;
    robot.motion_sequences.at("cup_left_to_right").steps = {via, ready};
  }
};

TEST_F(B3HandoverFixture, SendsBothPreparationStepsTogetherBeforeContactAndGrasp) {
  CupHandoverMotion motion(robot, config, *context, executor, scene, "left");
  std::string reason;
  ASSERT_TRUE(motion.start("left", "cup", reason)) << reason;
  run(motion);
  ASSERT_TRUE(motion.result().sequence_completed) << motion.result().detail;
  ASSERT_EQ(executor.continuous.size(), 1u);
  const auto & stages = executor.continuous.front();
  ASSERT_EQ(stages.size(), 2u);
  EXPECT_EQ(stages[0].name, "cup_ready_via");
  EXPECT_EQ(stages[1].name, "cup_ready");
  EXPECT_EQ(stages[0].left_target, stages[1].left_target);
  EXPECT_EQ(stages[0].right_target, (std::vector<double>{.2}));
  EXPECT_EQ(stages[1].right_target, (std::vector<double>{.3}));
  for (const auto & step : stages) {
    EXPECT_EQ(step.type, "dual_joint");
    EXPECT_TRUE(step.gripper_target.empty());
    EXPECT_EQ(step.pipeline, "ompl");
    EXPECT_EQ(step.planner, "RRTConnectkConfigDefault");
    EXPECT_DOUBLE_EQ(step.velocity_scale, .3);
    EXPECT_DOUBLE_EQ(step.acceleration_scale, .3);
  }
  EXPECT_EQ(steps_at_scene, (std::vector<size_t>{2, 4, 4}));
  ASSERT_EQ(executor.steps.size(), 6u);
  EXPECT_EQ(executor.steps[2].name, "cup_insert");
  EXPECT_EQ(executor.steps[3].name, "receiver_close");
  EXPECT_EQ(executor.steps[4].name, "giver_release");
  EXPECT_EQ(executor.steps[5].name, "cup_retreat");
}

TEST_F(B3HandoverFixture, PreparationFailureNeverInsertsClosesOrSwapsTheCup) {
  CupHandoverMotion motion(robot, config, *context, executor, scene, "left");
  std::string reason;
  ASSERT_TRUE(motion.start("left", "cup", reason)) << reason;
  run(motion, 2);
  EXPECT_EQ(motion.result().state, "FAILED");
  EXPECT_EQ(executor.continuous.size(), 1u);
  EXPECT_EQ(executor.steps.size(), 2u);
  EXPECT_TRUE(scene.scenes.empty());
}

TEST_F(B3HandoverFixture, CancelDuringPreparationNeverInsertsClosesOrSwapsTheCup) {
  CupHandoverMotion motion(robot, config, *context, executor, scene, "left");
  std::string reason;
  ASSERT_TRUE(motion.start("left", "cup", reason)) << reason;
  for (int i = 0; i < 10 && executor.continuous.empty(); ++i) {
    feedback();
    motion.tick();
  }
  ASSERT_EQ(executor.continuous.size(), 1u);
  motion.cancel();
  run(motion);
  EXPECT_EQ(motion.result().state, "CANCELLED");
  EXPECT_EQ(executor.steps.size(), 2u);
  EXPECT_TRUE(scene.scenes.empty());
}

TEST_F(B3HandoverFixture, PreviewReportsOnlyInsertPoseWithoutPlanningPreparation) {
  CupHandoverMotion motion(robot, config, *context, executor, scene, "left");
  std::string reason;
  ASSERT_TRUE(motion.start("left", "cup", reason, false)) << reason;
  motion.tick();
  EXPECT_TRUE(motion.result().sequence_completed);
  EXPECT_TRUE(executor.continuous.empty());
  EXPECT_TRUE(executor.steps.empty());
  EXPECT_TRUE(scene.scenes.empty());
}

class ContinuousHandoverFixture : public CupHandoverFixture {
protected:
  void SetUp() override {
    CupHandoverFixture::SetUp();
    robot.smooth_motion = true;
    robot.cup_handover_continuous = true;
    Step ready = taught("cup_ready", "dual_joint", "", {});
    ready.left_target = {.1};
    ready.right_target = {.3};
    ready.joint_line = true;
    ready.velocity_scale = ready.acceleration_scale = .4;
    ready.tolerance = M_PI / 180;
    Step insert = ready;
    insert.name = "cup_insert_joint";
    insert.right_target = {.5};
    insert.hold_arm = "left";
    insert.velocity_scale = insert.acceleration_scale = .2;
    robot.motion_sequences.at("cup_left_to_right").steps = {ready};
    MotionSequence continuous;
    continuous.steps = {insert};
    robot.motion_sequences["cup_left_to_right_continuous"] = continuous;
  }

  // Like run(), but the first continuous path ends with `outcome`; moved: the arm left its start.
  void run_rejecting(CupHandoverMotion & motion, ExecutionResult outcome, bool moved = false) {
    size_t seen = 0;
    bool rejected = false;
    for (int i = 0; i < 80 && motion.running(); ++i) {
      if (!rejected && executor.continuous.size() == 1 &&
          executor.current.state == ExecutionState::Running) {
        rejected = true;
        if (moved) arm_joint = .1;
        feedback();
        executor.current = outcome;
      } else {
        feedback();
        complete();
      }
      motion.tick();
      while (seen < scene.scenes.size()) {
        steps_at_scene.push_back(executor.steps.size());
        ++seen;
      }
    }
  }

  std::vector<std::string> step_names() const {
    std::vector<std::string> names;
    for (const auto & step : executor.steps) names.push_back(step.name);
    return names;
  }

  static bool contact_allowed(const moveit_msgs::msg::PlanningScene & s) {
    const auto & acm = s.allowed_collision_matrix;
    if (acm.entry_names.empty() || acm.entry_names[0] != "demo_place_cup") return false;
    for (size_t i = 1; i < acm.entry_names.size(); ++i) {
      if (acm.entry_names[i].rfind("gripper_r_rh_p12_rn_", 0) != 0 ||
          !acm.entry_values[0].enabled[i]) {
        return false;
      }
    }
    return acm.entry_names.size() > 1;
  }

  static bool contact_revoked(const moveit_msgs::msg::PlanningScene & s) {
    const auto & acm = s.allowed_collision_matrix;
    if (acm.entry_names.size() < 2 || acm.entry_names[0] != "demo_place_cup") return false;
    for (const auto & row : acm.entry_values) {
      for (const bool allowed : row.enabled) {
        if (allowed) return false;
      }
    }
    return true;
  }
};

TEST_F(ContinuousHandoverFixture, ReadyAndInsertRunAsOnePathThenOnlyTheCloseFollows) {
  CupHandoverMotion motion(robot, config, *context, executor, scene, "left");
  std::string reason;
  ASSERT_TRUE(motion.start("left", "cup", reason)) << reason;
  run(motion);
  ASSERT_TRUE(motion.result().sequence_completed) << motion.result().detail;
  ASSERT_EQ(executor.continuous.size(), 1u);
  const auto & path = executor.continuous.front();
  ASSERT_EQ(path.size(), 2u);
  EXPECT_EQ(path[0].name, "cup_ready");
  EXPECT_EQ(path[0].strict_objects, (std::vector<std::string>{"demo_place_cup"}));
  EXPECT_EQ(path[0].tcp_line_tolerance, 0);
  EXPECT_EQ(path[1].name, "cup_insert_joint");
  EXPECT_EQ(path[1].arm, "right");
  EXPECT_TRUE(path[1].endpoints_only);
  EXPECT_TRUE(path[1].strict_objects.empty()); // Receiver contact allowed during the insert.
  EXPECT_DOUBLE_EQ(path[1].tcp_line_tolerance, robot.cup_handover_insert_line_tolerance);
  EXPECT_EQ(path[1].left_target, path[0].left_target);
  EXPECT_EQ(step_names(), (std::vector<std::string>{"cup_ready", "cup_insert_joint",
                              "receiver_close", "giver_release", "cup_retreat"}));
  // Contact is allowed before anything moves; detach and attach follow the close.
  ASSERT_EQ(scene.scenes.size(), 3u);
  EXPECT_EQ(steps_at_scene, (std::vector<size_t>{0, 3, 3}));
  EXPECT_TRUE(contact_allowed(scene.scenes[0]));
  EXPECT_EQ(scene.scenes[2].robot_state.attached_collision_objects.at(0).link_name,
      robot.arms.at("right").tcp);
}

TEST_F(ContinuousHandoverFixture, RejectionBeforeMotionRevokesContactAndRunsSeparateSteps) {
  CupHandoverMotion motion(robot, config, *context, executor, scene, "left");
  std::string reason;
  ASSERT_TRUE(motion.start("left", "cup", reason)) << reason;
  run_rejecting(motion, {ExecutionState::Failed, "PATH_PREPARATION_FAILED", "in collision"});
  ASSERT_TRUE(motion.result().sequence_completed) << motion.result().detail;
  EXPECT_EQ(step_names(), (std::vector<std::string>{"cup_ready", "cup_insert_joint", "cup_ready",
                              "cup_insert", "receiver_close", "giver_release", "cup_retreat"}));
  // Allow, revoke before the separate cup_ready, allow again before cup_insert, detach, attach.
  ASSERT_EQ(scene.scenes.size(), 5u);
  EXPECT_EQ(steps_at_scene, (std::vector<size_t>{0, 2, 3, 5, 5}));
  EXPECT_TRUE(contact_allowed(scene.scenes[0]));
  EXPECT_TRUE(contact_revoked(scene.scenes[1]));
  EXPECT_TRUE(contact_allowed(scene.scenes[2]));
}

TEST_F(ContinuousHandoverFixture, PathNotStartedFallsBackToSeparateSteps) {
  executor.sequence_supported = false;
  CupHandoverMotion motion(robot, config, *context, executor, scene, "left");
  std::string reason;
  ASSERT_TRUE(motion.start("left", "cup", reason)) << reason;
  run(motion);
  ASSERT_TRUE(motion.result().sequence_completed) << motion.result().detail;
  EXPECT_EQ(step_names(), (std::vector<std::string>{"cup_ready", "cup_insert", "receiver_close",
                              "giver_release", "cup_retreat"}));
  ASSERT_EQ(scene.scenes.size(), 5u);
  EXPECT_TRUE(contact_revoked(scene.scenes[1]));
}

TEST_F(ContinuousHandoverFixture, FailureAfterMotionNeverClosesOrSwapsTheCup) {
  CupHandoverMotion motion(robot, config, *context, executor, scene, "left");
  std::string reason;
  ASSERT_TRUE(motion.start("left", "cup", reason)) << reason;
  run_rejecting(motion, {ExecutionState::Failed, "EXECUTION_FAILED", "controller aborted"}, true);
  EXPECT_EQ(motion.result().state, "FAILED");
  EXPECT_EQ(motion.result().code, "EXECUTION_FAILED");
  EXPECT_EQ(step_names(), (std::vector<std::string>{"cup_ready", "cup_insert_joint"}));
  ASSERT_EQ(scene.scenes.size(), 1u); // Only the contact allowance; the cup stays on the giver.
  EXPECT_TRUE(scene.scenes[0].robot_state.attached_collision_objects.empty());
}

TEST_F(ContinuousHandoverFixture, ContinuousStepsAreOfferedOnlyWhenEnabled) {
  CupHandoverMotion motion(robot, config, *context, executor, scene, "left");
  std::string reason;
  const auto steps = motion.continuous_steps(reason);
  ASSERT_EQ(steps.size(), 2u) << reason;
  EXPECT_EQ(steps[0].name, "cup_ready");
  EXPECT_EQ(steps[1].name, "cup_insert_joint");
  EXPECT_TRUE(steps[1].endpoints_only);
  robot.cup_handover_continuous = false;
  EXPECT_TRUE(motion.continuous_steps(reason).empty());
  EXPECT_EQ(reason, "disabled");
}

TEST_F(ContinuousHandoverFixture, AfterInsertStartsAtTheGraspWithoutContactSceneOrPath) {
  CupHandoverMotion motion(robot, config, *context, executor, scene, "left");
  motion.begin_after_insert(); // Before start(): ignored, start() resets the motion.
  std::string reason;
  ASSERT_TRUE(motion.start("left", "cup", reason)) << reason;
  motion.begin_after_insert();
  run(motion);
  ASSERT_TRUE(motion.result().sequence_completed) << motion.result().detail;
  EXPECT_TRUE(executor.continuous.empty());
  EXPECT_EQ(step_names(), (std::vector<std::string>{"receiver_close", "giver_release",
                              "cup_retreat"})); // No cup_ready, no LIN insert.
  // Detach and attach only: the pick already allowed receiver contact.
  ASSERT_EQ(scene.scenes.size(), 2u);
  EXPECT_EQ(steps_at_scene, (std::vector<size_t>{1, 1}));
  EXPECT_EQ(scene.scenes[1].robot_state.attached_collision_objects.at(0).link_name,
      robot.arms.at("right").tcp);
}

TEST_F(ContinuousHandoverFixture, CancelDuringThePathNeverClosesOrSwapsTheCup) {
  CupHandoverMotion motion(robot, config, *context, executor, scene, "left");
  std::string reason;
  ASSERT_TRUE(motion.start("left", "cup", reason)) << reason;
  for (int i = 0; i < 10 && executor.continuous.empty(); ++i) {
    feedback();
    motion.tick();
  }
  ASSERT_EQ(executor.continuous.size(), 1u);
  // The motion must tick the executor while the path runs (preparation, execution, timeout).
  const int before = executor.ticks;
  feedback();
  motion.tick();
  EXPECT_GT(executor.ticks, before);
  motion.cancel();
  run(motion);
  EXPECT_EQ(motion.result().state, "CANCELLED");
  EXPECT_EQ(step_names(), (std::vector<std::string>{"cup_ready", "cup_insert_joint"}));
  EXPECT_EQ(scene.scenes.size(), 1u);
}

TEST_F(ContinuousHandoverFixture, DisabledOrMismatchedGiverTargetKeepsSeparateSteps) {
  for (const bool disable : {true, false}) {
    executor.steps.clear();
    executor.continuous.clear();
    scene.scenes.clear();
    robot.cup_handover_continuous = disable ? false : true;
    robot.motion_sequences.at("cup_left_to_right_continuous").steps[0].left_target =
        disable ? std::vector<double>{.1} : std::vector<double>{.2};
    CupHandoverMotion motion(robot, config, *context, executor, scene, "left");
    std::string reason;
    ASSERT_TRUE(motion.start("left", "cup", reason)) << reason;
    run(motion);
    ASSERT_TRUE(motion.result().sequence_completed) << motion.result().detail;
    EXPECT_TRUE(executor.continuous.empty());
    EXPECT_EQ(step_names(), (std::vector<std::string>{"cup_ready", "cup_insert", "receiver_close",
                                "giver_release", "cup_retreat"}));
    EXPECT_EQ(scene.scenes.size(), 3u); // Unchanged flow: contact, detach, attach.
  }
}

class B2HandoverFixture : public CupHandoverFixture {
protected:
  void SetUp() override {
    CupHandoverFixture::SetUp();
    config.other_arm_return_sequence = "right_return";
    MotionSequence transfer, grasp, release, returning;
    transfer.steps = {taught("receiver_open", "gripper", "left", {0.})};
    grasp.steps = {taught("cup_insert", "linear", "left", {.38, -.05, .95, 0, 0, 0, 1}),
        taught("receiver_close", "gripper", "left", {.8})};
    release.steps = {taught("giver_release", "gripper", "right", {0.}),
        taught("cup_retreat", "linear", "right", {.38, -.16, 1., 0, 0, 0, 1}),
        taught("giver_via", "joint", "right", {.1}),
        taught("giver_home", "joint", "right", {.2})};
    returning.steps = {taught("giver_home_via", "joint", "right", {.3}),
        taught("giver_home", "joint", "right", {.2})};
    robot.motion_sequences["cup_right_to_left"] = transfer;
    robot.motion_sequences["cup_right_to_left_grasp"] = grasp;
    robot.motion_sequences["cup_right_to_left_release"] = release;
    robot.motion_sequences["right_return"] = returning;
  }
};

TEST_F(B2HandoverFixture, IndependentReleaseStopsAtRetreatWithoutChangingTheConfiguredSequence) {
  CupHandoverMotion back(robot, config, *context, executor, scene, "right");
  std::string reason;
  ASSERT_TRUE(back.start("right", "cup", reason)) << reason;
  run(back);
  ASSERT_TRUE(back.result().sequence_completed) << back.result().detail;
  std::vector<std::string> names;
  for (const auto & step : executor.steps) names.push_back(step.name);
  EXPECT_EQ(names, (std::vector<std::string>{"receiver_open", "cup_insert", "receiver_close",
      "giver_release", "cup_retreat"}));
  EXPECT_EQ(back.result().last_completed_step, "cup_retreat");
  EXPECT_EQ(robot.motion_sequences.at("cup_right_to_left_release").steps.size(), 4u);
  ASSERT_EQ(scene.scenes.size(), 3u);
  EXPECT_EQ(steps_at_scene, (std::vector<size_t>{1, 3, 3}));
  EXPECT_EQ(scene.scenes.back().robot_state.attached_collision_objects[0].link_name,
      robot.arms.at("left").tcp);
}

TEST_F(B2HandoverFixture, PairedModeRetainsBothLegacyReturnSteps) {
  config.independent_return = false;
  config.other_arm_return_sequence.clear();
  robot.motion_sequences.erase("right_return");
  CupHandoverMotion back(robot, config, *context, executor, scene, "right");
  std::string reason;
  ASSERT_TRUE(back.start("right", "cup", reason)) << reason;
  run(back);
  ASSERT_TRUE(back.result().sequence_completed) << back.result().detail;
  ASSERT_EQ(executor.steps.size(), 7u);
  EXPECT_EQ(executor.steps[5].name, "giver_via");
  EXPECT_EQ(executor.steps[6].name, "giver_home");
}

TEST_F(B2HandoverFixture, MissingIndependentReturnConfigurationRejectsBeforeAnyMotion) {
  CupHandoverMotion back(robot, config, *context, executor, scene, "right");
  std::string reason;
  config.other_arm_return_sequence.clear();
  EXPECT_FALSE(back.start("right", "cup", reason));
  config.other_arm_return_sequence = "right_return";
  robot.motion_sequences.erase("right_return");
  EXPECT_FALSE(back.start("right", "cup", reason));
  EXPECT_TRUE(executor.steps.empty());
  EXPECT_TRUE(scene.scenes.empty());
}

TEST_F(B2HandoverFixture, PlaceReturnSequenceMustBeALoadedRightJointSequence) {
  CupHandoverMotion back(robot, config, *context, executor, scene, "right");
  std::string reason;
  config.place_return_sequence = "cup_right_return";
  EXPECT_FALSE(back.is_ready_to_start("right", "cup", reason)); // Not loaded.
  EXPECT_NE(reason.find("cup_right_return"), std::string::npos) << reason;
  MotionSequence direct;
  direct.steps = {taught("giver_home", "joint", "right", {.2})};
  robot.motion_sequences["cup_right_return"] = direct;
  EXPECT_TRUE(independent_return_error(robot, config).empty());
  reason.clear();
  EXPECT_TRUE(back.is_ready_to_start("right", "cup", reason)) << reason;
  robot.motion_sequences["cup_right_return"].steps.front().arm = "left";
  EXPECT_FALSE(independent_return_error(robot, config).empty());
  robot.motion_sequences["cup_right_return"].steps = {
      taught("cup_retreat", "linear", "right", {.38, -.16, 1., 0, 0, 0, 1})};
  EXPECT_FALSE(independent_return_error(robot, config).empty());
  EXPECT_FALSE(back.is_ready_to_start("right", "cup", reason));
  config.place_return_sequence.clear(); // Back to right_return only.
  EXPECT_TRUE(independent_return_error(robot, config).empty());
  EXPECT_TRUE(executor.steps.empty());
}

TEST_F(B2HandoverFixture, PreviewWithoutReturnConfigurationDoesNotMoveOrSwapTheCup) {
  config.other_arm_return_sequence.clear();
  CupHandoverMotion back(robot, config, *context, executor, scene, "right");
  std::string reason;
  ASSERT_TRUE(back.start("right", "cup", reason, false)) << reason;
  back.tick();
  EXPECT_TRUE(back.result().sequence_completed);
  EXPECT_TRUE(executor.steps.empty());
  EXPECT_TRUE(scene.scenes.empty());
}

class CupBackReturnFixture : public B2HandoverFixture {
protected:
  void SetUp() override {
    B2HandoverFixture::SetUp();
    robot.smooth_motion = true;
    robot.cup_back_return_sequence = "cup_back_right_return";
    auto exit = taught("cup_exit", "joint", "right", {.1});
    exit.endpoints_only = exit.exit_along_line = true;
    auto home = taught("giver_home", "joint", "right", {.2});
    home.strict_objects = {"demo_place_cup"};
    robot.motion_sequences[robot.cup_back_return_sequence].steps = {exit, home};
    motion = std::make_unique<CupHandoverMotion>(robot, config, *context, executor, scene, "right");
    motion->set_side_callbacks({
        [this](const std::string & name, const Step & release) {
          EXPECT_EQ(name, robot.cup_back_return_sequence);
          EXPECT_EQ(release.target, std::vector<double>{0.});
          EXPECT_EQ(executor.steps.back().name, "giver_release");
          EXPECT_EQ(scene.scenes.size(), 3u);
          EXPECT_EQ(scene.scenes.back().robot_state.attached_collision_objects.at(0).link_name,
              robot.arms.at("left").tcp);
          ++prepares;
        },
        [this](const std::string & name, std::string &) {
          EXPECT_EQ(name, robot.cup_back_return_sequence);
          EXPECT_EQ(executor.current.state, ExecutionState::Succeeded);
          ++starts;
          return true;
        },
        [this] { return side; },
        [this] { ++cancels; side.state = ExecutionState::Cancelling; },
        [this] { ++discards; },
        [this](const std::string & name) { EXPECT_EQ(name, "cup_exit"); return passed; },
    });
  }

  void reach_dispatch() {
    std::string reason;
    ASSERT_TRUE(motion->start("right", "cup", reason)) << reason;
    for (int i = 0; i < 40 && starts == 0 && motion->running(); ++i) {
      feedback();
      complete();
      motion->tick();
    }
    ASSERT_EQ(starts, 1);
    EXPECT_EQ(prepares, 1);
    EXPECT_EQ(discards, 1);
    ASSERT_EQ(executor.steps.size(), 4u);
    EXPECT_EQ(executor.steps.back().name, "giver_release");
  }

  std::unique_ptr<CupHandoverMotion> motion;
  ExecutionResult side{ExecutionState::Running, {}, {}};
  bool passed{false};
  int prepares{0}, starts{0}, discards{0}, cancels{0};
};

TEST_F(CupBackReturnFixture, AcceptedGoalStillWaitsForTheExitAndSkipsLinRetreat) {
  ASSERT_NO_FATAL_FAILURE(reach_dispatch());
  passed = true;
  motion->tick();
  EXPECT_TRUE(motion->running());
  side.motion_sent = side.goal_response_pending = true;
  motion->tick();
  EXPECT_TRUE(motion->running());
  side.goal_response_pending = passed = false;
  motion->tick();
  EXPECT_TRUE(motion->running());
  passed = true;
  motion->tick();
  EXPECT_TRUE(motion->result().sequence_completed);
  EXPECT_EQ(motion->result().last_completed_step, "cup_exit");
  EXPECT_EQ(executor.steps.size(), 4u);
}

TEST_F(CupBackReturnFixture, BeforeMotionFailureRunsTheExistingLinRetreat) {
  ASSERT_NO_FATAL_FAILURE(reach_dispatch());
  side = {ExecutionState::Failed, "PATH_PREPARATION_FAILED", "collision"};
  side.retryable_before_motion = true;
  run(*motion);
  EXPECT_TRUE(motion->result().sequence_completed);
  EXPECT_FALSE(motion->side_return_started());
  ASSERT_EQ(executor.steps.size(), 5u);
  EXPECT_EQ(executor.steps.back().name, "cup_retreat");
}

TEST_F(CupBackReturnFixture, FailureAfterDispatchKeepsCupAttachedAndSkipsLinRetreat) {
  ASSERT_NO_FATAL_FAILURE(reach_dispatch());
  side = {ExecutionState::Failed, "EXECUTION_FAILED", "controller failed"};
  side.motion_sent = true;
  motion->tick();
  EXPECT_EQ(motion->result().code, "SIDE_ARM_FAILED");
  EXPECT_EQ(executor.steps.size(), 4u);
  ASSERT_EQ(scene.scenes.size(), 3u);
  EXPECT_EQ(scene.scenes.back().robot_state.attached_collision_objects.at(0).link_name,
      robot.arms.at("left").tcp);
}

TEST_F(CupBackReturnFixture, CancelDuringReleaseDiscardsPreparationAndSendsNoReturn) {
  std::string reason;
  ASSERT_TRUE(motion->start("right", "cup", reason)) << reason;
  for (int i = 0; i < 40 && prepares == 0; ++i) {
    feedback();
    complete();
    motion->tick();
  }
  ASSERT_EQ(prepares, 1);
  motion->cancel();
  run(*motion);
  EXPECT_EQ(motion->result().state, "CANCELLED");
  EXPECT_EQ(discards, 1);
  EXPECT_EQ(starts, 0);
  EXPECT_EQ(executor.steps.size(), 4u);
}

TEST_F(CupBackReturnFixture, CancelWhileWaitingForExitWaitsForTheSideStop) {
  ASSERT_NO_FATAL_FAILURE(reach_dispatch());
  side.motion_sent = true;
  motion->cancel();
  motion->tick();
  EXPECT_TRUE(motion->running());
  side.state = ExecutionState::Cancelled;
  motion->tick();
  EXPECT_EQ(motion->result().state, "CANCELLED");
  EXPECT_EQ(cancels, 1);
  EXPECT_EQ(executor.steps.size(), 4u);
}

TEST_F(CupBackReturnFixture, DispatchTimeoutFallsBackOnlyAfterTheUnsentReturnIsCancelled) {
  robot.planning_time = .001;
  ASSERT_NO_FATAL_FAILURE(reach_dispatch());
  std::this_thread::sleep_for(std::chrono::milliseconds(2));
  motion->tick();
  EXPECT_EQ(cancels, 1);
  EXPECT_TRUE(motion->running());
  EXPECT_EQ(executor.steps.size(), 4u);
  side.state = ExecutionState::Cancelled;
  run(*motion);
  EXPECT_TRUE(motion->result().sequence_completed);
  EXPECT_EQ(motion->result().last_completed_step, "cup_retreat");
}

TEST_F(CupBackReturnFixture, SentButUnansweredGoalTimesOutWithoutLinRetreat) {
  robot.planning_time = .001;
  ASSERT_NO_FATAL_FAILURE(reach_dispatch());
  side.motion_sent = side.goal_response_pending = true;
  std::this_thread::sleep_for(2ms);
  motion->tick();
  EXPECT_EQ(cancels, 1);
  side.state = ExecutionState::Cancelled;
  motion->tick();
  EXPECT_EQ(motion->result().code, "SIDE_ARM_FAILED");
  EXPECT_EQ(executor.steps.size(), 4u);
}

TEST_F(CupBackReturnFixture, EmptySwitchRunsLegacyLinWithoutSidePreparation) {
  robot.cup_back_return_sequence.clear();
  std::string reason;
  ASSERT_TRUE(motion->start("right", "cup", reason)) << reason;
  run(*motion);
  EXPECT_TRUE(motion->result().sequence_completed);
  EXPECT_EQ(motion->result().last_completed_step, "cup_retreat");
  EXPECT_EQ(prepares, 0);
  EXPECT_EQ(starts, 0);
}

TEST_F(CupBackReturnFixture, PreviewAndLeftGiverNeverStartTheRightReturn) {
  std::string reason;
  ASSERT_TRUE(motion->start("right", "cup", reason, false)) << reason;
  motion->tick();
  EXPECT_TRUE(motion->result().sequence_completed);
  EXPECT_TRUE(executor.steps.empty());
  CupHandoverMotion left(robot, config, *context, executor, scene, "left");
  EXPECT_TRUE(left.side_return_sequence().empty());
  ASSERT_TRUE(left.start("left", "cup", reason)) << reason;
  run(left);
  EXPECT_TRUE(left.result().sequence_completed);
  EXPECT_EQ(left.result().last_completed_step, "cup_retreat");
  EXPECT_EQ(prepares, 0);
  EXPECT_EQ(starts, 0);
}

TEST_F(CupHandoverFixture, RightGiverHandsTheCupBackToTheLeft) {
  config.independent_return = false;
  MotionSequence open, grasp, release;
  open.steps = {taught("receiver_open", "gripper", "left", {0.})};
  open.steps[0].duration = 1;
  grasp.steps = {taught("cup_insert", "linear", "left", {.38, -.05, .95, 0, 0, 0, 1}),
      taught("receiver_close", "gripper", "left", {.8})};
  grasp.steps[1].duration = 1;
  grasp.steps[1].gripper_wait_only = true;
  release.steps = {taught("giver_release", "gripper", "right", {0.}),
      taught("cup_retreat", "linear", "right", {.38, -.16, 1., 0, 0, 0, 1}),
      taught("giver_home", "joint", "right", {.2})};
  release.steps[0].duration = 1;
  robot.motion_sequences["cup_right_to_left"] = open;
  robot.motion_sequences["cup_right_to_left_grasp"] = grasp;
  robot.motion_sequences["cup_right_to_left_release"] = release;
  CupHandoverMotion back(robot, config, *context, executor, scene, "right");
  std::string reason;
  EXPECT_FALSE(back.start("left", "cup", reason, true)); // The right hand holds the cup.
  ASSERT_TRUE(back.start("right", "cup", reason, true)) << reason;
  size_t seen = 0;
  for (int i = 0; i < 80 && back.running(); ++i) {
    feedback();
    complete();
    back.tick();
    while (seen < scene.scenes.size()) {
      steps_at_scene.push_back(executor.steps.size());
      ++seen;
    }
  }
  ASSERT_TRUE(back.result().sequence_completed) << back.result().detail;
  const std::vector<std::string> expected = {
      "receiver_open", "cup_insert", "receiver_close", "giver_release", "cup_retreat", "giver_home"};
  ASSERT_EQ(executor.steps.size(), expected.size());
  for (size_t i = 0; i < expected.size(); ++i) {
    EXPECT_EQ(executor.steps[i].name, expected[i]);
  }
  ASSERT_EQ(scene.scenes.size(), 3u);
  EXPECT_EQ(steps_at_scene, (std::vector<size_t>{1, 3, 3}));
  const auto & contact = scene.scenes[0].allowed_collision_matrix;
  for (size_t i = 1; i < contact.entry_names.size(); ++i) {
    EXPECT_EQ(contact.entry_names[i].rfind("gripper_l_rh_p12_rn_", 0), 0u);
  }
  EXPECT_EQ(scene.scenes[1].robot_state.attached_collision_objects[0].link_name,
      robot.arms.at("right").tcp);
  EXPECT_EQ(scene.scenes[2].robot_state.attached_collision_objects[0].link_name,
      robot.arms.at("left").tcp);
}

class CupPourFixture : public ApproachFixture {
protected:
  void SetUp() override {
    ApproachFixture::SetUp();
    MotionSequence grasp; // The pour checks the right TCP against this transfer hold.
    grasp.steps = {taught("cup_insert", "linear", "right", {.38, .04, 1., .5, -.5, .5, .5})};
    robot.motion_sequences["cup_left_to_right_grasp"] = grasp;
    hold_tcp();
  }

  void hold_tcp(double dx = 0) {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.frame_id = robot.planning_frame;
    tf.header.stamp = node->now();
    tf.child_frame_id = robot.arms.at("right").tcp;
    tf.transform.translation.x = .38 + dx;
    tf.transform.translation.y = .04;
    tf.transform.translation.z = 1.;
    tf.transform.rotation.x = .5;
    tf.transform.rotation.y = -.5;
    tf.transform.rotation.z = .5;
    tf.transform.rotation.w = .5;
    broadcaster->sendTransform(tf);
    for (int i = 0; i < 3; ++i) {
      ros.spin_some();
      std::this_thread::sleep_for(2ms);
    }
  }

  void basket(double x = .412) {
    geometry_msgs::msg::PoseStamped b;
    b.header.frame_id = robot.planning_frame;
    b.pose.position.x = x;
    b.pose.position.y = -.247;
    b.pose.position.z = .725;
    b.pose.orientation.w = 1;
    context->observe_basket(b);
  }

  void run(CupPourMotion & pour, size_t failing_after = 99) {
    for (int i = 0; i < 60 && pour.running(); ++i) {
      feedback();
      if (executor.steps.size() >= failing_after &&
          executor.current.state == ExecutionState::Running) {
        executor.current = {ExecutionState::Failed, "PLANNING_FAILED", "no path"};
      } else {
        complete();
      }
      pour.tick();
    }
  }

  PourConfig pc = test_pour_config();
};

TEST_F(CupPourFixture, RejectsWithoutBasketAwayFromHoldOrWithTheLeftHand) {
  CupPourMotion pour(robot, config, pc, *context, executor, scene);
  std::string reason;
  EXPECT_FALSE(pour.start("right", "cup", reason, true));
  EXPECT_NE(reason.find("No basket"), std::string::npos) << reason;
  basket();
  EXPECT_FALSE(pour.start("left", "cup", reason, true));
  hold_tcp(.05);
  EXPECT_FALSE(pour.start("right", "cup", reason, true));
  EXPECT_NE(reason.find("transfer hold"), std::string::npos) << reason;
  EXPECT_TRUE(executor.steps.empty());
}

TEST(PourConfig, IndependentTiltScalesHaveDefaultsAndLoadReadOnlyOverrides) {
  PourConfig defaults = test_pour_config();
  EXPECT_DOUBLE_EQ(defaults.tilt_speed, .60);
  EXPECT_DOUBLE_EQ(defaults.tilt_acceleration, .30);
  EXPECT_DOUBLE_EQ(defaults.ptp_speed, .40);
  auto default_node = std::make_shared<rclcpp::Node>("pour_tilt_defaults", cup_speed_options());
  const auto loaded = load_pour_config(*default_node, SpeedConfig(*default_node));
  EXPECT_DOUBLE_EQ(loaded.tilt_speed, defaults.tilt_speed);
  EXPECT_DOUBLE_EQ(loaded.tilt_acceleration, defaults.tilt_acceleration);
  const auto options = cup_speed_options({rclcpp::Parameter("speeds.pour.tilt_lift_lin.velocity", .23),
      rclcpp::Parameter("speeds.pour.tilt_lift_lin.acceleration", .11),
      rclcpp::Parameter("speeds.pour.above.velocity", .35)});
  auto node = std::make_shared<rclcpp::Node>("pour_tilt_override", options);
  const auto configured = load_pour_config(*node, SpeedConfig(*node));
  EXPECT_DOUBLE_EQ(configured.tilt_speed, .23);
  EXPECT_DOUBLE_EQ(configured.tilt_acceleration, .11);
  EXPECT_DOUBLE_EQ(configured.ptp_speed, .35);
  EXPECT_TRUE(node->describe_parameter("speeds.pour.tilt_lift_lin.velocity").read_only);
  EXPECT_TRUE(node->describe_parameter("speeds.pour.tilt_lift_lin.acceleration").read_only);
}

TEST(PourConfig, RejectsInvalidTiltScalesDuringValidationAndLoading) {
  for (const std::string field : {"velocity", "acceleration"}) {
    for (double value : {0., -.1, 1.01, std::numeric_limits<double>::infinity(),
             std::numeric_limits<double>::quiet_NaN()}) {
      PourConfig config = test_pour_config();
      (field == "velocity" ? config.tilt_speed : config.tilt_acceleration) = value;
      EXPECT_FALSE(config.validate().empty()) << field << "=" << value;
      if (value > 1.0 && std::isfinite(value)) continue; // The resolver caps effective scales.
      const auto options = cup_speed_options({rclcpp::Parameter("speeds.pour.tilt_lift_lin." + field, value)});
      auto node = std::make_shared<rclcpp::Node>("pour_tilt_invalid", options);
      EXPECT_THROW(SpeedConfig{*node}, std::invalid_argument);
    }
  }
}

TEST_F(CupPourFixture, WholeDurationIncludesAcceptanceApproachAndFinalReturnWithoutA15sTimer) {
  basket();
  CupPourMotion pour(robot, config, pc, *context, executor, scene);
  pour.request_accepted(Clock::now() - std::chrono::seconds(20));
  std::string reason;
  ASSERT_TRUE(pour.start("right", "cup", reason));
  for (int i = 0; i < 60 && executor.steps.empty(); ++i) {
    feedback();
    pour.tick();
  }
  ASSERT_EQ(executor.steps.back().name, "pour_above");
  EXPECT_FALSE(pour.total_duration().has_value());
  for (int i = 0; i < 60 && executor.steps.back().name != "pour_return"; ++i) {
    feedback();
    complete();
    pour.tick();
  }
  ASSERT_EQ(executor.steps.back().name, "pour_return");
  EXPECT_TRUE(pour.running());
  EXPECT_FALSE(pour.total_duration().has_value());
  run(pour);
  ASSERT_TRUE(pour.result().sequence_completed) << pour.result().detail;
  ASSERT_TRUE(pour.total_duration().has_value());
  EXPECT_GE(*pour.total_duration(), 20.0);
  const auto completed = pour.total_duration();
  pour.tick();
  pour.cancel();
  EXPECT_EQ(pour.total_duration(), completed);
}

TEST_F(CupPourFixture, WholeDurationIsRecordedOnceForCancellation) {
  basket();
  CupPourMotion pour(robot, config, pc, *context, executor, scene);
  pour.request_accepted(Clock::now() - std::chrono::seconds(20));
  std::string reason;
  ASSERT_TRUE(pour.start("right", "cup", reason));
  pour.cancel();
  EXPECT_EQ(pour.result().state, "CANCELLED");
  ASSERT_TRUE(pour.total_duration().has_value());
  EXPECT_GE(*pour.total_duration(), 20.0);
  const auto completed = pour.total_duration();
  pour.tick();
  pour.cancel();
  EXPECT_EQ(pour.total_duration(), completed);
}

TEST_F(CupPourFixture, WholeDurationIsRecordedOnceForApproachFailure) {
  basket();
  CupPourMotion pour(robot, config, pc, *context, executor, scene);
  pour.request_accepted(Clock::now() - std::chrono::seconds(20));
  std::string reason;
  ASSERT_TRUE(pour.start("right", "cup", reason));
  for (int i = 0; i < 60 && executor.steps.empty(); ++i) {
    feedback();
    pour.tick();
  }
  executor.current = {ExecutionState::Failed, "EXECUTION_FAILED", "approach failed"};
  pour.tick();
  EXPECT_EQ(pour.result().state, "FAILED");
  ASSERT_TRUE(pour.total_duration().has_value());
  EXPECT_GE(*pour.total_duration(), 20.0);
  const auto completed = pour.total_duration();
  pour.tick();
  EXPECT_EQ(pour.total_duration(), completed);
}

TEST_F(CupPourFixture, StopUnconfirmedDuringTheChainStaysLatched) {
  basket();
  CupPourMotion pour(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pour.start("right", "cup", reason));
  for (int i = 0; i < 60 && executor.continuous.empty(); ++i) {
    feedback();
    complete();
    pour.tick();
  }
  ASSERT_EQ(executor.continuous.size(), 1u);
  pour.cancel();
  executor.current = {ExecutionState::StopUnconfirmed, "STOP_UNCONFIRMED", "stop not confirmed",
      "pour_tilt"};
  pour.tick();
  EXPECT_EQ(pour.result().state, "FAULT");
  EXPECT_EQ(pour.result().code, "STOP_UNCONFIRMED");
  EXPECT_TRUE(pour.blocks_other_motion());
  EXPECT_FALSE(pour.start("right", "cup", reason));
  EXPECT_EQ(executor.continuous.size(), 1u);
}

geometry_msgs::msg::Pose hold_pose() {
  geometry_msgs::msg::Pose tcp;
  tcp.position.x = .38;
  tcp.position.y = .04;
  tcp.position.z = 1.0;
  tcp.orientation.x = .5;
  tcp.orientation.y = -.5;
  tcp.orientation.z = .5;
  tcp.orientation.w = .5;
  return tcp;
}

geometry_msgs::msg::Pose basket_at(double x, double y, double z, double yaw_deg) {
  geometry_msgs::msg::Pose basket;
  basket.position.x = x;
  basket.position.y = y;
  basket.position.z = z;
  basket.orientation.z = std::sin(yaw_deg * M_PI / 360);
  basket.orientation.w = std::cos(yaw_deg * M_PI / 360);
  return basket;
}

tf2::Vector3 vec(const geometry_msgs::msg::Point & p) {
  return {p.x, p.y, p.z};
}

// Lip in base_link for a TCP pose, from the plan's lip offset in the TCP frame.
tf2::Vector3 lip_at(const PourSweepPlan & plan, const tf2::Vector3 & p, const tf2::Quaternion & q) {
  return p + tf2::quatRotate(q, tf2::Vector3(plan.lip_in_tcp.x, plan.lip_in_tcp.y, plan.lip_in_tcp.z));
}

tf2::Vector3 lip_at(const PourSweepPlan & plan, const geometry_msgs::msg::Pose & pose) {
  tf2::Quaternion q;
  tf2::fromMsg(pose.orientation, q);
  return lip_at(plan, vec(pose.position), q);
}

TEST(PourGeometry, SweepPutsTheLipOnTheStartAndEndTargets) {
  const auto pc = test_pour_config();
  for (const auto & basket : {basket_at(.412, -.247, .725, 90), basket_at(.512, -.264, .727, 0)}) {
    std::string reason;
    const auto plan = plan_pour_sweep(hold_pose(), basket, .165, pc, reason);
    ASSERT_TRUE(plan) << reason;
    const double height = basket.position.z + pc.wall_height + pc.sweep_clearance;
    EXPECT_NEAR(plan->start_lip.z, height, 1e-9);
    EXPECT_NEAR(plan->end_lip.z, height, 1e-9);
    EXPECT_GT(plan->start_lip.y, plan->end_lip.y + .05); // Sweeps robot left to right.
    EXPECT_LT((lip_at(*plan, plan->tilted) - vec(plan->start_lip)).length(), 1e-3);
    // High tilt: lip straight above the start target by the approach raise.
    EXPECT_LT((lip_at(*plan, plan->high) - vec(plan->start_lip) -
                  tf2::Vector3(0, 0, plan->raise)).length(), 1e-3);
    ASSERT_EQ(plan->ends.size(), 1u + pc.fallback_angles_deg.size());
    ASSERT_EQ(plan->end_angles, (std::vector<double>{130, 115, 100}));
    for (const auto & end : plan->ends) {
      EXPECT_LT((lip_at(*plan, end) - vec(plan->end_lip)).length(), 1e-3);
    }
    // Upright start: the hand turned as the round trip turns it, start TCP below above by raise.
    EXPECT_NEAR(plan->above.position.z - plan->lowered.position.z, plan->raise, 1e-9);
    EXPECT_NEAR(plan->lowered.position.x, plan->tilted.position.x, 1e-9);
    for (size_t i = 0; i < plan->ends.size(); ++i) {
      EXPECT_NEAR(plan->uprights[i].position.x, plan->ends[i].position.x, 1e-9);
      EXPECT_NEAR(plan->uprights[i].position.y, plan->ends[i].position.y, 1e-9);
      EXPECT_NEAR(plan->uprights[i].position.z, plan->ends[i].position.z, 1e-9);
      EXPECT_GE(plan->end_raises[i], 0.0);
      // Lift: straight up from the end TCP, upright hand, at least the needed raise.
      EXPECT_NEAR(plan->lifts[i].position.x, plan->ends[i].position.x, 1e-9);
      EXPECT_NEAR(plan->lifts[i].position.y, plan->ends[i].position.y, 1e-9);
      EXPECT_NEAR(plan->lifts[i].position.z - plan->ends[i].position.z,
          std::max(pc.sweep_lift, plan->end_raises[i]), 1e-9);
      EXPECT_EQ(plan->lifts[i].orientation, plan->lowered.orientation);
      // Lift midpoint: halfway up, half untilted.
      EXPECT_NEAR(plan->lift_mids[i].position.y, plan->ends[i].position.y, 1e-9);
      EXPECT_NEAR(plan->lift_mids[i].position.z,
          (plan->ends[i].position.z + plan->lifts[i].position.z) / 2, 1e-9);
      tf2::Quaternion qe, qm, qu;
      tf2::fromMsg(plan->ends[i].orientation, qe);
      tf2::fromMsg(plan->lift_mids[i].orientation, qm);
      tf2::fromMsg(plan->lifts[i].orientation, qu);
      EXPECT_NEAR(qe.angleShortestPath(qm), qm.angleShortestPath(qu), 1e-6);
    }
  }
}

TEST(PourGeometry, SweepClearanceLowersTheLipAndRaisesTheApproach) {
  auto pc = test_pour_config();
  const auto basket = basket_at(.412, -.247, .725, 90);
  std::string reason;
  const auto high = plan_pour_sweep(hold_pose(), basket, .165, pc, reason);
  pc.sweep_clearance = .03;
  const auto low = plan_pour_sweep(hold_pose(), basket, .165, pc, reason);
  ASSERT_TRUE(high && low) << reason;
  EXPECT_NEAR(high->start_lip.z - low->start_lip.z, .115 - .03, 1e-9);
  EXPECT_NEAR(high->tilted.position.z - low->tilted.position.z, .085, 1e-9);
  EXPECT_GT(low->raise, high->raise); // The upright cup still clears the walls.
  EXPECT_NEAR(low->above.position.z - low->tilted.position.z, low->raise, 1e-9);
  for (size_t i = 0; i < low->ends.size(); ++i) {
    EXPECT_GE(low->lifts[i].position.z - low->ends[i].position.z, low->end_raises[i] - 1e-9);
  }
}

TEST(PourGeometry, SweepLipMovesLeftToRightAtTheTargetHeight) {
  auto pc = test_pour_config();
  pc.sweep_start_shift = .075;
  pc.sweep_start_angle_deg = 95;
  pc.sweep_clearance = .03;
  const auto basket = basket_at(.412, -.247, .725, 90);
  std::string reason;
  const auto plan = plan_pour_sweep(hold_pose(), basket, .165, pc, reason);
  ASSERT_TRUE(plan) << reason;
  EXPECT_GT(plan->start_lip.y, basket.position.y);
  EXPECT_LT(plan->end_lip.y, basket.position.y);
  ASSERT_EQ(plan->sweep_mids.size(), plan->ends.size());
  const auto start_lip = vec(plan->start_lip), mid_lip = vec(plan->mid_lip);
  const auto end_lip = vec(plan->end_lip);
  for (size_t angle = 0; angle < plan->ends.size(); ++angle) {
    const auto & middle = plan->sweep_mids[angle];
    EXPECT_LT((lip_at(*plan, middle) - mid_lip).length(), 1e-6);
    const auto check_segment = [&](const auto & start, const auto & end, const auto & from,
                                   const auto & to) {
      tf2::Quaternion qs, qe;
      tf2::fromMsg(start.orientation, qs);
      tf2::fromMsg(end.orientation, qe);
      double previous_y = from.y() + 1e-6;
      // Pilz LIN interpolates position and orientation separately between lip targets.
      for (int sample = 0; sample <= 20; ++sample) {
        const double u = sample / 20.0;
        const auto p = vec(start.position).lerp(vec(end.position), u);
        const auto lip = lip_at(*plan, p, qs.slerp(qe, u));
        EXPECT_LT((lip - from.lerp(to, u)).length(), .001) << "u=" << u;
        EXPECT_LE(lip.y(), previous_y + 1e-6);
        previous_y = lip.y();
      }
    };
    check_segment(plan->tilted, middle, start_lip, mid_lip);
    check_segment(middle, plan->ends[angle], mid_lip, end_lip);
  }
}

TEST(PourGeometry, SweepKeepsBothTargetsInsideARotatedBasket) {
  auto pc = test_pour_config();
  pc.sweep_start_shift = .15;
  pc.sweep_end_shift = -.15;
  for (double yaw : {0., 30., 90.}) {
    const auto basket = basket_at(.45, -.25, .72, yaw);
    std::string reason;
    const auto plan = plan_pour_sweep(hold_pose(), basket, .165, pc, reason);
    ASSERT_TRUE(plan) << reason;
    EXPECT_TRUE(plan->start_clamped) << yaw;
    EXPECT_TRUE(plan->end_clamped) << yaw;
    const double c = std::cos(yaw * M_PI / 180), s = std::sin(yaw * M_PI / 180);
    for (const auto & lip : {plan->start_lip, plan->end_lip}) {
      const double dx = lip.x - basket.position.x, dy = lip.y - basket.position.y;
      EXPECT_LE(std::abs(dx * c + dy * s), pc.inner_length / 2 - pc.inner_margin + 1e-9) << yaw;
      EXPECT_LE(std::abs(-dx * s + dy * c), pc.inner_width / 2 - pc.inner_margin + 1e-9) << yaw;
    }
  }
  pc.sweep_start_shift = 0; // Center: never clamped.
  std::string reason;
  const auto plan = plan_pour_sweep(hold_pose(), basket_at(.45, -.25, .72, 30), .165, pc, reason);
  ASSERT_TRUE(plan) << reason;
  EXPECT_FALSE(plan->start_clamped);
}

// |q1.q2| is 1 for the same rotation (q and -q included).
double same_rotation(const geometry_msgs::msg::Quaternion & a, const geometry_msgs::msg::Quaternion & b) {
  return std::abs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w);
}

TEST(PourGeometry, SweepRiseGoesUpAndInwardKeepingTheTilt) {
  auto pc = test_pour_config();
  pc.sweep_start_shift = .075;
  pc.sweep_end_shift = -.11;
  pc.sweep_rise = .06;
  pc.sweep_rise_untilt = 0;
  const auto basket = basket_at(.412, -.247, .725, 90);
  std::string reason;
  pc.sweep_rise_inward = 0;
  const auto straight = plan_pour_sweep(hold_pose(), basket, .165, pc, reason);
  pc.sweep_rise_inward = .03;
  const auto inward = plan_pour_sweep(hold_pose(), basket, .165, pc, reason);
  ASSERT_TRUE(straight && inward) << reason;
  ASSERT_EQ(straight->rises.size(), straight->ends.size());
  ASSERT_EQ(inward->rises.size(), inward->ends.size());
  tf2::Vector3 toward_start = vec(inward->start_lip) - vec(inward->end_lip);
  toward_start.setZ(0);
  toward_start.normalize();
  for (size_t i = 0; i < inward->ends.size(); ++i) {
    // d = 0: straight above the end TCP by h.
    const auto up = vec(straight->rises[i].position) - vec(straight->ends[i].position);
    EXPECT_LT((up - tf2::Vector3(0, 0, .06)).length(), 1e-9);
    EXPECT_NEAR(same_rotation(straight->rises[i].orientation, straight->ends[i].orientation), 1, 1e-9);
    // d > 0: h up, d horizontally from the end lip target toward the start target.
    const auto move = vec(inward->rises[i].position) - vec(inward->ends[i].position);
    EXPECT_NEAR(move.z(), .06, 1e-9);
    const tf2::Vector3 flat(move.x(), move.y(), 0);
    EXPECT_LT((flat - toward_start * .03).length(), 1e-9);
    EXPECT_GT(move.y(), 0); // Robot left, away from the -y wall.
    EXPECT_NEAR(same_rotation(inward->rises[i].orientation, inward->ends[i].orientation), 1, 1e-9);
    EXPECT_EQ(inward->lifts[i], straight->lifts[i]); // Existing poses unchanged.
  }
  pc.sweep_rise_untilt = .5; // Half untilted: the same orientation as lift_mids.
  const auto half = plan_pour_sweep(hold_pose(), basket, .165, pc, reason);
  ASSERT_TRUE(half) << reason;
  for (size_t i = 0; i < half->ends.size(); ++i) {
    EXPECT_EQ(half->rises[i].position, inward->rises[i].position);
    EXPECT_NEAR(same_rotation(half->rises[i].orientation, half->lift_mids[i].orientation), 1, 1e-9);
  }
}

TEST(PourGeometry, SweepRiseFollowsTheSweepLineInARotatedBasket) {
  auto pc = test_pour_config();
  pc.sweep_start_shift = .15; // Clamped at some yaws: the targets follow the basket box.
  pc.sweep_end_shift = -.15;
  pc.sweep_rise = .04;
  pc.sweep_rise_inward = .05;
  for (double yaw : {0., 30., 90.}) {
    std::string reason;
    const auto plan = plan_pour_sweep(hold_pose(), basket_at(.45, -.25, .72, yaw), .165, pc, reason);
    ASSERT_TRUE(plan) << reason;
    tf2::Vector3 toward_start = vec(plan->start_lip) - vec(plan->end_lip);
    toward_start.setZ(0);
    ASSERT_GT(toward_start.length(), .05) << yaw;
    toward_start.normalize();
    for (size_t i = 0; i < plan->ends.size(); ++i) {
      const auto move = vec(plan->rises[i].position) - vec(plan->ends[i].position);
      EXPECT_NEAR(move.z(), .04, 1e-9) << yaw;
      EXPECT_LT((tf2::Vector3(move.x(), move.y(), 0) - toward_start * .05).length(), 1e-9) << yaw;
    }
  }
}

TEST(PourConfig, SweepValidationAndLoading) {
  EXPECT_TRUE(test_pour_config().validate().empty());
  const auto rejected = [](const std::function<void(PourConfig &)> & change) {
    auto c = test_pour_config();
    change(c);
    return !c.validate().empty();
  };
  EXPECT_TRUE(rejected([](PourConfig & c) { c.sweep_start_angle_deg = 131; }));
  EXPECT_TRUE(rejected([](PourConfig & c) { c.sweep_start_angle_deg = 5; }));
  EXPECT_TRUE(rejected([](PourConfig & c) { c.fallback_angles_deg = {115, 95}; }));
  EXPECT_TRUE(rejected([](PourConfig & c) { c.sweep_start_shift = .16; }));
  EXPECT_TRUE(rejected([](PourConfig & c) { c.sweep_end_shift = -.16; }));
  EXPECT_TRUE(rejected([](PourConfig & c) { c.sweep_speed = 0; }));
  EXPECT_TRUE(rejected([](PourConfig & c) { c.sweep_speed = 1.1; }));
  EXPECT_TRUE(rejected([](PourConfig & c) { c.sweep_acceleration = 0; }));
  EXPECT_TRUE(rejected([](PourConfig & c) { c.sweep_hold = -.1; }));
  EXPECT_TRUE(rejected([](PourConfig & c) { c.sweep_hold = 31; }));
  EXPECT_TRUE(rejected([](PourConfig & c) {
    c.sweep_hold = std::numeric_limits<double>::quiet_NaN();
  }));
  EXPECT_TRUE(rejected([](PourConfig & c) { c.sweep_lift = -.01; }));
  EXPECT_TRUE(rejected([](PourConfig & c) { c.sweep_lift = .21; }));
  EXPECT_FALSE(rejected([](PourConfig & c) { c.sweep_lift = 0; }));
  EXPECT_TRUE(rejected([](PourConfig & c) { c.sweep_clearance = -.01; }));
  EXPECT_TRUE(rejected([](PourConfig & c) { c.sweep_clearance = .21; }));
  EXPECT_TRUE(rejected([](PourConfig & c) { c.sweep_tilt_speed = 0; }));
  EXPECT_TRUE(rejected([](PourConfig & c) { c.sweep_tilt_speed = 1.1; }));
  EXPECT_TRUE(rejected([](PourConfig & c) { c.sweep_tilt_acceleration = 0; }));
  EXPECT_TRUE(rejected([](PourConfig & c) { c.sweep_high_angle_deg = 101; })); // Above start.
  EXPECT_TRUE(rejected([](PourConfig & c) { c.sweep_high_angle_deg = 5; }));
  EXPECT_TRUE(rejected([](PourConfig & c) { c.sweep_rise = -.01; }));
  EXPECT_TRUE(rejected([](PourConfig & c) { c.sweep_rise = .21; }));
  EXPECT_TRUE(rejected([](PourConfig & c) { c.sweep_rise_inward = -.01; }));
  EXPECT_TRUE(rejected([](PourConfig & c) { c.sweep_rise_inward = .16; }));
  EXPECT_TRUE(rejected([](PourConfig & c) { c.sweep_rise_line_tolerance = 0; }));
  EXPECT_TRUE(rejected([](PourConfig & c) { c.sweep_rise_line_tolerance = .06; }));
  EXPECT_TRUE(rejected([](PourConfig & c) { c.sweep_rise_untilt = -.1; }));
  EXPECT_TRUE(rejected([](PourConfig & c) { c.sweep_rise_untilt = 1.1; }));
  EXPECT_FALSE(rejected([](PourConfig & c) { c.sweep_rise = 0; c.sweep_rise_inward = 0; }));
  EXPECT_FALSE(rejected([](PourConfig & c) { c.fallback_angles_deg = {115, 100}; }));
  const auto options = cup_speed_options({rclcpp::Parameter("pour.sweep_end_shift", -.1), rclcpp::Parameter("pour.sweep_hold", .5)});
  auto node = std::make_shared<rclcpp::Node>("pour_sweep_override", options);
  const auto loaded = load_pour_config(*node, SpeedConfig(*node));
  EXPECT_DOUBLE_EQ(loaded.sweep_end_shift, -.1);
  EXPECT_DOUBLE_EQ(loaded.sweep_hold, .5);
  EXPECT_DOUBLE_EQ(loaded.sweep_start_angle_deg, 100);
  EXPECT_DOUBLE_EQ(loaded.sweep_lift, .06);
  EXPECT_DOUBLE_EQ(loaded.sweep_clearance, .115);
  EXPECT_DOUBLE_EQ(loaded.sweep_tilt_speed, .5);
  EXPECT_DOUBLE_EQ(loaded.sweep_tilt_acceleration, .25);
  EXPECT_DOUBLE_EQ(loaded.sweep_high_angle_deg, 85);
  EXPECT_FALSE(loaded.sweep_continuous_return);
  EXPECT_DOUBLE_EQ(loaded.sweep_rise, .06);
  EXPECT_DOUBLE_EQ(loaded.sweep_rise_inward, .03);
  EXPECT_DOUBLE_EQ(loaded.sweep_rise_line_tolerance, .005);
  EXPECT_DOUBLE_EQ(loaded.sweep_rise_untilt, .5);
  EXPECT_TRUE(node->describe_parameter("pour.sweep_rise").read_only);
  const auto bad = cup_speed_options({rclcpp::Parameter("pour.sweep_start_angle_deg", 140.)});
  auto bad_node = std::make_shared<rclcpp::Node>("pour_sweep_invalid", bad);
  EXPECT_THROW(load_pour_config(*bad_node, SpeedConfig(*bad_node)), std::invalid_argument);
}

class CupSweepFixture : public CupPourFixture {
protected:
  void SetUp() override {
    CupPourFixture::SetUp();
    pc.sweep_clearance = .03;
    pc.sweep_tilt_speed = .9;
    pc.sweep_tilt_acceleration = .45;
    pc.sweep_continuous_return = false; // These tests keep the stop-go lift after the hold.
  }

  std::optional<PourSweepPlan> expected_plan() {
    geometry_msgs::msg::PoseStamped b;
    b.pose.position.x = .412;
    b.pose.position.y = -.247;
    b.pose.position.z = .725;
    b.pose.orientation.w = 1;
    std::string reason;
    return plan_pour_sweep(hold_pose(), b.pose, config.cup_height, pc, reason);
  }

  std::vector<std::string> names() const {
    std::vector<std::string> out;
    for (const auto & step : executor.steps) out.push_back(step.name);
    return out;
  }

  void move_right_arm() {
    sensor_msgs::msg::JointState moved;
    moved.header.stamp = node->now();
    moved.name = {robot.arms.at("right").joints[0]};
    moved.position = {.2};
    moved.velocity = {0};
    context->observe_joints(moved);
  }

  // Fails the running step named `name` on its first `count` starts; completes the others.
  void run_failing(CupPourMotion & pour, const std::string & name, int count,
      const std::string & code = "PATH_PREPARATION_FAILED") {
    int failed = 0;
    for (int i = 0; i < 80 && pour.running(); ++i) {
      feedback();
      if (executor.current.state == ExecutionState::Running && executor.steps.back().name == name &&
          failed < count) {
        ++failed;
        executor.current = {ExecutionState::Failed, code, "failure " + std::to_string(failed)};
      } else {
        complete();
      }
      pour.tick();
    }
  }
};

TEST_F(CupSweepFixture, SweepsAsOneChainThenHoldsLiftsAndReturns) {
  basket();
  const auto plan = expected_plan();
  ASSERT_TRUE(plan);
  CupPourMotion pour(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pour.start("right", "cup", reason, true)) << reason;
  run(pour);
  ASSERT_TRUE(pour.result().sequence_completed) << pour.result().detail;
  ASSERT_EQ(executor.continuous.size(), 1u);
  ASSERT_EQ(executor.continuous[0].size(), 4u);
  EXPECT_EQ(names(), (std::vector<std::string>{"pour_above", "pour_tilt", "pour_lower",
      "pour_sweep_mid", "pour_sweep", "pour_hold", "pour_lift_mid", "pour_lift", "pour_return"}));
  const auto & above = executor.steps.front();
  EXPECT_NEAR(above.target[2], plan->above.position.z, 1e-6);
  const auto & chain = executor.continuous[0];
  EXPECT_EQ(chain[0].name, "pour_tilt");
  EXPECT_EQ(chain[0].type, "pose");
  EXPECT_DOUBLE_EQ(chain[0].velocity_scale, pc.sweep_tilt_speed);
  EXPECT_DOUBLE_EQ(chain[0].acceleration_scale, pc.sweep_tilt_acceleration);
  EXPECT_NEAR(chain[0].target[0], plan->high.position.x, 1e-6);
  EXPECT_NEAR(chain[0].target[1], plan->high.position.y, 1e-6);
  EXPECT_NEAR(chain[0].target[2], plan->high.position.z, 1e-6);
  EXPECT_TRUE(chain[0].endpoints_only); // Turns: checked joint lines, not dense LIN knots.
  EXPECT_EQ(chain[1].name, "pour_lower");
  EXPECT_FALSE(chain[1].endpoints_only); // Straight down onto the start target.
  EXPECT_NEAR(chain[1].target[2], plan->tilted.position.z, 1e-6);
  EXPECT_NEAR(chain[1].target[6], plan->tilted.orientation.w, 1e-6);
  EXPECT_EQ(chain[2].name, "pour_sweep_mid");
  EXPECT_NEAR(chain[2].target[2], plan->sweep_mids[0].position.z, 1e-6);
  ASSERT_TRUE(chain[2].point_path && chain[3].point_path);
  EXPECT_EQ(chain[2].point_path->start, plan->start_lip);
  EXPECT_EQ(chain[2].point_path->end, plan->mid_lip);
  EXPECT_EQ(chain[3].point_path->start, plan->mid_lip);
  EXPECT_EQ(chain[3].point_path->end, plan->end_lip);
  const auto & sweep_end = chain.back();
  EXPECT_FALSE(sweep_end.endpoints_only);
  EXPECT_EQ(sweep_end.name, "pour_sweep");
  EXPECT_EQ(sweep_end.type, "linear");
  EXPECT_DOUBLE_EQ(sweep_end.velocity_scale, pc.sweep_speed);
  EXPECT_DOUBLE_EQ(sweep_end.acceleration_scale, pc.sweep_acceleration);
  EXPECT_NEAR(sweep_end.target[0], plan->ends[0].position.x, 1e-6);
  EXPECT_NEAR(sweep_end.target[1], plan->ends[0].position.y, 1e-6);
  EXPECT_NEAR(sweep_end.target[2], plan->ends[0].position.z, 1e-6);
  const auto & lift_mid = executor.steps[executor.steps.size() - 3];
  EXPECT_EQ(lift_mid.name, "pour_lift_mid");
  EXPECT_EQ(lift_mid.type, "pose");
  const auto & lift = executor.steps[executor.steps.size() - 2];
  EXPECT_EQ(lift.name, "pour_lift");
  EXPECT_EQ(lift.type, "linear");
  EXPECT_DOUBLE_EQ(lift.velocity_scale, pc.tilt_speed);
  EXPECT_DOUBLE_EQ(lift.acceleration_scale, pc.tilt_acceleration);
  EXPECT_NEAR(lift.target[2], plan->lifts[0].position.z, 1e-6);
  EXPECT_NEAR(lift.target[6], plan->lowered.orientation.w, 1e-6);
  const auto hold = std::find_if(executor.steps.begin(), executor.steps.end(),
      [](const Step & s) { return s.name == "pour_hold"; });
  ASSERT_NE(hold, executor.steps.end());
  EXPECT_DOUBLE_EQ(hold->duration, pc.sweep_hold);
  EXPECT_EQ(executor.steps.back().type, "joint");
  EXPECT_EQ(executor.steps.back().target, std::vector<double>{0.0}); // Start joints.
  EXPECT_EQ(context->snapshot().phase, "CUP_POUR_COMPLETE");
  EXPECT_NE(pour.result().detail.find("100 -> 130 deg (joint-line tilt)"), std::string::npos)
      << pour.result().detail;
  EXPECT_TRUE(scene.scenes.empty());
}

TEST_F(CupSweepFixture, TheChainIsTickedByThePour) {
  basket();
  CupPourMotion pour(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pour.start("right", "cup", reason, true)) << reason;
  for (int i = 0; i < 60 && executor.continuous.empty(); ++i) {
    feedback();
    complete();
    pour.tick();
  }
  ASSERT_EQ(executor.continuous.size(), 1u);
  const int before = executor.ticks;
  pour.tick();
  pour.tick();
  EXPECT_GE(executor.ticks, before + 2);
  EXPECT_TRUE(pour.running());
}

TEST_F(CupSweepFixture, JointLineTiltRejectedFallsBackToTheLinTiltAtTheSameAngle) {
  basket();
  const auto plan = expected_plan();
  ASSERT_TRUE(plan);
  CupPourMotion pour(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pour.start("right", "cup", reason, true)) << reason;
  run_failing(pour, "pour_sweep", 1);
  ASSERT_TRUE(pour.result().sequence_completed) << pour.result().detail;
  ASSERT_GE(executor.continuous.size(), 2u);
  const auto & lin_chain = executor.continuous[1];
  ASSERT_EQ(lin_chain.size(), 3u); // pour_tilt straight down to the start, then the sweep.
  EXPECT_EQ(lin_chain[0].name, "pour_tilt");
  EXPECT_FALSE(lin_chain[0].endpoints_only);
  EXPECT_NEAR(lin_chain[0].target[2], plan->tilted.position.z, 1e-6);
  EXPECT_NEAR(lin_chain.back().target[2], plan->ends[0].position.z, 1e-6); // Same end angle.
  const auto & detail = pour.result().detail;
  EXPECT_NE(detail.find("130 deg sweep (joint-line tilt) failed before moving (failure 1)"),
      std::string::npos) << detail;
  EXPECT_NE(detail.find("100 -> 130 deg (LIN tilt)"), std::string::npos) << detail;
}

TEST_F(CupSweepFixture, ChainFailureBeforeMotionRetriesSmallerEndAngles) {
  basket();
  const auto plan = expected_plan();
  ASSERT_TRUE(plan);
  CupPourMotion pour(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pour.start("right", "cup", reason, true)) << reason;
  run_failing(pour, "pour_sweep", 4); // Both tilts at 130 and at 115.
  ASSERT_TRUE(pour.result().sequence_completed) << pour.result().detail;
  ASSERT_EQ(executor.continuous.size(), 5u);
  for (size_t i = 0; i < 5; ++i) {
    EXPECT_NEAR(executor.continuous[i].back().target[2], plan->ends[i / 2].position.z, 1e-6);
    EXPECT_EQ(executor.continuous[i].size(), i % 2 ? 3u : 4u); // Joint-line, then LIN.
  }
  const auto & detail = pour.result().detail;
  EXPECT_NE(detail.find("100 -> 100 deg (joint-line tilt)"), std::string::npos) << detail;
  EXPECT_NE(detail.find("130 deg sweep (LIN tilt) failed before moving (failure 2)"),
      std::string::npos) << detail;
  EXPECT_NE(detail.find("115 deg sweep (LIN tilt) failed before moving (failure 4)"),
      std::string::npos) << detail;
  EXPECT_EQ(executor.steps.back().name, "pour_return");
  const auto lift = std::find_if(executor.steps.begin(), executor.steps.end(),
      [](const Step & s) { return s.name == "pour_lift"; });
  ASSERT_NE(lift, executor.steps.end());
  EXPECT_NEAR(lift->target[1], plan->lifts[2].position.y, 1e-6); // Lift of the 100 deg end.
}

TEST_F(CupSweepFixture, ChainStopsWhenEveryEndAngleFails) {
  basket();
  CupPourMotion pour(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pour.start("right", "cup", reason, true)) << reason;
  run_failing(pour, "pour_sweep", 99);
  EXPECT_EQ(pour.result().state, "FAILED");
  EXPECT_EQ(executor.continuous.size(), 6u); // Joint-line and LIN tilt at each end angle.
  EXPECT_EQ(executor.steps.back().name, "pour_sweep"); // Never holds or returns.
}

TEST_F(CupSweepFixture, ChainFailureAfterTheArmMovedIsNotRetried) {
  basket();
  CupPourMotion pour(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pour.start("right", "cup", reason, true)) << reason;
  for (int i = 0; i < 80 && pour.running(); ++i) {
    feedback();
    if (executor.current.state == ExecutionState::Running &&
        executor.steps.back().name == "pour_sweep") {
      move_right_arm();
      executor.current = {ExecutionState::Failed, "EXECUTION_FAILED", "tracking error"};
      pour.tick();
      break;
    }
    complete();
    pour.tick();
  }
  EXPECT_EQ(pour.result().state, "FAILED");
  EXPECT_EQ(executor.continuous.size(), 1u);
  EXPECT_EQ(executor.steps.back().name, "pour_sweep");
}

TEST_F(CupSweepFixture, LiftRejectedBeforeMotionFallsBackToLin) {
  basket();
  CupPourMotion pour(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pour.start("right", "cup", reason, true)) << reason;
  run_failing(pour, "pour_lift_mid", 1);
  ASSERT_TRUE(pour.result().sequence_completed) << pour.result().detail;
  std::vector<Step> mids;
  for (const auto & step : executor.steps) {
    if (step.name == "pour_lift_mid") mids.push_back(step);
  }
  ASSERT_EQ(mids.size(), 2u);
  EXPECT_EQ(mids[0].type, "pose");
  EXPECT_EQ(mids[1].type, "linear");
  EXPECT_EQ(mids[0].target, mids[1].target);
  EXPECT_EQ(executor.steps.back().name, "pour_return");
  EXPECT_NE(pour.result().detail.find("pour_lift_mid (PTP) failed before moving (failure 1)"),
      std::string::npos) << pour.result().detail;
}

TEST_F(CupSweepFixture, LiftFailingTwiceLeavesTheCupTiltedOverTheBasket) {
  basket();
  CupPourMotion pour(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pour.start("right", "cup", reason, true)) << reason;
  run_failing(pour, "pour_lift_mid", 99);
  EXPECT_EQ(pour.result().state, "FAILED");
  const auto steps = names();
  EXPECT_EQ(std::count(steps.begin(), steps.end(), "pour_lift_mid"), 2);
  EXPECT_EQ(steps.back(), "pour_lift_mid"); // Never returns, never untilts in place.
  EXPECT_NE(pour.result().detail.find("may still be tilted over the basket"), std::string::npos)
      << pour.result().detail;
}

TEST_F(CupSweepFixture, LiftFailureAfterTheArmMovedIsNotRetried) {
  basket();
  CupPourMotion pour(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pour.start("right", "cup", reason, true)) << reason;
  for (int i = 0; i < 80 && pour.running(); ++i) {
    feedback();
    if (executor.current.state == ExecutionState::Running &&
        executor.steps.back().name == "pour_lift") {
      move_right_arm();
      executor.current = {ExecutionState::Failed, "EXECUTION_FAILED", "tracking error"};
      pour.tick();
      break;
    }
    complete();
    pour.tick();
  }
  EXPECT_EQ(pour.result().state, "FAILED");
  EXPECT_EQ(executor.continuous.size(), 1u);
  EXPECT_EQ(executor.steps.back().name, "pour_lift");
  EXPECT_EQ(pour.result().last_completed_step, "pour_lift_mid");
  EXPECT_NE(pour.result().detail.find("may still be tilted over the basket"), std::string::npos)
      << pour.result().detail;
}

TEST_F(CupSweepFixture, ReturnFailureAfterTheLiftIsNotRescued) {
  basket();
  CupPourMotion pour(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pour.start("right", "cup", reason, true)) << reason;
  run_failing(pour, "pour_return", 1);
  EXPECT_EQ(pour.result().state, "FAILED"); // Cup already upright above the basket.
  EXPECT_EQ(executor.steps.back().name, "pour_return");
  const auto all = names();
  EXPECT_EQ(std::count(all.begin(), all.end(), "pour_untilt"), 0);
}

TEST_F(CupSweepFixture, ReturnFailureAfterTheArmMovedFails) {
  basket();
  CupPourMotion pour(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pour.start("right", "cup", reason, true)) << reason;
  for (int i = 0; i < 80 && pour.running(); ++i) {
    feedback();
    if (executor.current.state == ExecutionState::Running &&
        executor.steps.back().name == "pour_return") {
      move_right_arm();
      executor.current = {ExecutionState::Failed, "EXECUTION_FAILED", "return aborted"};
      pour.tick();
      break;
    }
    complete();
    pour.tick();
  }
  EXPECT_EQ(pour.result().state, "FAILED");
  EXPECT_EQ(executor.steps.back().name, "pour_return");
  const auto all = names();
  EXPECT_EQ(std::count(all.begin(), all.end(), "pour_untilt"), 0);
}

TEST_F(CupSweepFixture, CancelDuringTheChainLeavesTheCupTilted) {
  basket();
  CupPourMotion pour(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pour.start("right", "cup", reason, true)) << reason;
  for (int i = 0; i < 60 && executor.continuous.empty(); ++i) {
    feedback();
    complete();
    pour.tick();
  }
  ASSERT_EQ(executor.continuous.size(), 1u);
  pour.cancel();
  pour.tick();
  EXPECT_EQ(pour.result().state, "CANCELLED");
  EXPECT_NE(pour.result().detail.find("cup may still be tilted"), std::string::npos);
  EXPECT_EQ(executor.steps.back().name, "pour_sweep"); // No hold, untilt or return.
}

class CupSweepContinuousFixture : public CupSweepFixture {
protected:
  void SetUp() override {
    CupSweepFixture::SetUp();
    pc.sweep_continuous_return = true;
    robot.smooth_motion = true; // Blending pour_rise into the line needs smoothing.
  }

  void left_at(double position) {
    sensor_msgs::msg::JointState moved;
    moved.header.stamp = node->now();
    moved.name = {robot.arms.at("left").joints[0]};
    moved.position = {position};
    moved.velocity = {0};
    context->observe_joints(moved);
  }

  // Fails each named step once (the PTP lift_mid only, not its LIN retry); completes the rest.
  void run_failing_once(CupPourMotion & pour, std::vector<std::string> names) {
    for (int i = 0; i < 80 && pour.running(); ++i) {
      feedback();
      const auto & last = executor.steps.empty() ? Step{} : executor.steps.back();
      const auto it = std::find(names.begin(), names.end(), last.name);
      if (executor.current.state == ExecutionState::Running && it != names.end() &&
          (last.name != "pour_lift_mid" || last.type == "pose")) {
        names.erase(it);
        executor.current = {ExecutionState::Failed, "PATH_PREPARATION_FAILED", "no " + last.name};
      } else {
        complete();
      }
      pour.tick();
    }
  }
};

TEST_F(CupSweepContinuousFixture, RiseAndReturnLineLeaveTheHoldAsOneBundle) {
  basket();
  const auto plan = expected_plan();
  ASSERT_TRUE(plan);
  CupPourMotion pour(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pour.start("right", "cup", reason, true)) << reason;
  for (int i = 0; i < 80 && pour.running(); ++i) {
    feedback();
    left_at(.3); // The left arm moved after start(): the line keeps it where it is now.
    complete();
    pour.tick();
  }
  ASSERT_TRUE(pour.result().sequence_completed) << pour.result().detail;
  EXPECT_EQ(names(), (std::vector<std::string>{"pour_above", "pour_tilt", "pour_lower",
      "pour_sweep_mid", "pour_sweep", "pour_hold", "pour_rise", "pour_return_line"}));
  ASSERT_EQ(executor.continuous.size(), 2u); // The sweep chain, then rise + line together.
  const auto & bundle = executor.continuous[1];
  ASSERT_EQ(bundle.size(), 2u);
  const auto & rise = bundle[0];
  EXPECT_EQ(rise.name, "pour_rise");
  EXPECT_EQ(rise.type, "pose");
  EXPECT_TRUE(rise.endpoints_only);
  EXPECT_TRUE(rise.exit_along_line);
  EXPECT_TRUE(rise.blend_with_next);
  EXPECT_DOUBLE_EQ(rise.tcp_line_tolerance, pc.sweep_rise_line_tolerance);
  EXPECT_DOUBLE_EQ(rise.velocity_scale, pc.tilt_speed);
  EXPECT_DOUBLE_EQ(rise.acceleration_scale, pc.tilt_acceleration);
  const auto & r = plan->rises[0];
  EXPECT_EQ(rise.target, (std::vector<double>{r.position.x, r.position.y, r.position.z,
      r.orientation.x, r.orientation.y, r.orientation.z, r.orientation.w}));
  const auto & line = bundle[1];
  EXPECT_EQ(line.name, "pour_return_line");
  EXPECT_EQ(line.type, "dual_joint");
  EXPECT_EQ(line.arm, "right");
  EXPECT_TRUE(line.joint_line);
  EXPECT_FALSE(line.joint_line_replan);
  EXPECT_EQ(line.right_target, std::vector<double>{0.0}); // Pre-pour right joints.
  EXPECT_EQ(line.left_target, std::vector<double>{.3});   // Left joints as it stands now.
  EXPECT_DOUBLE_EQ(line.tolerance, M_PI / 180);
  EXPECT_DOUBLE_EQ(line.planning_tolerance, .0005);
  EXPECT_DOUBLE_EQ(line.velocity_scale, pc.return_scale.velocity);
  EXPECT_DOUBLE_EQ(line.acceleration_scale, pc.return_scale.acceleration);
}

TEST_F(CupSweepContinuousFixture, ContinuousRejectedBeforeMotionFallsBackToThePtpLift) {
  basket();
  CupPourMotion pour(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pour.start("right", "cup", reason, true)) << reason;
  run_failing(pour, "pour_return_line", 1);
  ASSERT_TRUE(pour.result().sequence_completed) << pour.result().detail;
  const auto all = names();
  EXPECT_EQ(std::vector<std::string>(all.end() - 6, all.end()),
      (std::vector<std::string>{"pour_hold", "pour_rise", "pour_return_line", "pour_lift_mid",
          "pour_lift", "pour_return"}));
  EXPECT_EQ(std::count(all.begin(), all.end(), "pour_hold"), 1); // No second hold.
  EXPECT_EQ(executor.steps[executor.steps.size() - 3].type, "pose"); // PTP lift_mid.
  const auto & detail = pour.result().detail;
  EXPECT_NE(detail.find("continuous return (pour_rise + pour_return_line) failed before moving "
                        "(failure 1)"), std::string::npos) << detail;
  EXPECT_NE(detail.find("return: PTP lift"), std::string::npos) << detail;
}

TEST_F(CupSweepContinuousFixture, ContinuousThenPtpLiftRejectedFallBackToTheLinLift) {
  basket();
  CupPourMotion pour(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pour.start("right", "cup", reason, true)) << reason;
  run_failing_once(pour, {"pour_return_line", "pour_lift_mid"});
  ASSERT_TRUE(pour.result().sequence_completed) << pour.result().detail;
  const auto all = names();
  EXPECT_EQ(std::vector<std::string>(all.end() - 7, all.end()),
      (std::vector<std::string>{"pour_hold", "pour_rise", "pour_return_line", "pour_lift_mid",
          "pour_lift_mid", "pour_lift", "pour_return"}));
  EXPECT_EQ(executor.steps[executor.steps.size() - 4].type, "pose");
  EXPECT_EQ(executor.steps[executor.steps.size() - 3].type, "linear");
  const auto & detail = pour.result().detail;
  EXPECT_NE(detail.find("continuous return (pour_rise + pour_return_line) failed before moving"),
      std::string::npos) << detail;
  EXPECT_NE(detail.find("pour_lift_mid (PTP) failed before moving (no pour_lift_mid)"),
      std::string::npos) << detail;
  EXPECT_NE(detail.find("return: LIN lift"), std::string::npos) << detail;
}

TEST_F(CupSweepContinuousFixture, ContinuousFailureAfterTheArmMovedIsNotRetried) {
  basket();
  CupPourMotion pour(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pour.start("right", "cup", reason, true)) << reason;
  for (int i = 0; i < 80 && pour.running(); ++i) {
    feedback();
    if (executor.current.state == ExecutionState::Running &&
        executor.steps.back().name == "pour_return_line") {
      move_right_arm();
      executor.current = {ExecutionState::Failed, "EXECUTION_FAILED", "tracking error"};
      pour.tick();
      break;
    }
    complete();
    pour.tick();
  }
  EXPECT_EQ(pour.result().state, "FAILED");
  EXPECT_EQ(executor.steps.back().name, "pour_return_line");
  const auto all = names();
  EXPECT_EQ(std::count(all.begin(), all.end(), "pour_lift_mid"), 0);
  EXPECT_EQ(pour.result().last_completed_step, "pour_hold");
  EXPECT_NE(pour.result().detail.find("may still be tilted over the basket"), std::string::npos)
      << pour.result().detail;
}

TEST_F(CupSweepContinuousFixture, ContinuousReturnCompletesThePour) {
  basket();
  CupPourMotion pour(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pour.start("right", "cup", reason, true)) << reason;
  run(pour);
  ASSERT_TRUE(pour.result().sequence_completed) << pour.result().detail;
  EXPECT_EQ(pour.result().state, "SUCCEEDED");
  EXPECT_EQ(context->snapshot().phase, "CUP_POUR_COMPLETE");
  EXPECT_EQ(executor.steps.back().name, "pour_return_line");
  const auto & detail = pour.result().detail;
  EXPECT_NE(detail.find("return: continuous"), std::string::npos) << detail;
  EXPECT_EQ(detail.find("failed before moving"), std::string::npos) << detail;
}

TEST_F(CupSweepFixture, PreviewReportsTheSweepEndPose) {
  basket();
  const auto plan = expected_plan();
  ASSERT_TRUE(plan);
  CupPourMotion pour(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pour.start("right", "cup", reason, false)) << reason;
  pour.tick();
  EXPECT_TRUE(pour.result().sequence_completed) << pour.result().detail;
  EXPECT_TRUE(executor.steps.empty());
  const auto & target = pour.approach_target().pose;
  EXPECT_NEAR(target.position.x, plan->ends[0].position.x, 1e-6);
  EXPECT_NEAR(target.position.y, plan->ends[0].position.y, 1e-6);
  EXPECT_NEAR(target.position.z, plan->ends[0].position.z, 1e-6);
  EXPECT_NEAR(target.orientation.w, plan->ends[0].orientation.w, 1e-6);
}

class CupFixedReplayFixture : public CupSweepContinuousFixture {
protected:
  void setup_replay(bool enabled = true, double live_angle = 125) {
    PourFixedTrajectory saved;
    saved.end_angle_deg = 125;
    saved.tilt_kind = "high";
    saved.frame = robot.planning_frame;
    saved.basket = {.412, -.247, .725, 0};
    saved.generated = "2026-12-02T12:00:00Z";
    saved.trajectory.joint_names = {"left_joint", "left_grip", "right_joint", "right_grip"};
    saved.start = {{"left_joint", .4}, {"left_grip", 0}, {"right_joint", arm_joint}, {"right_grip", .5}};
    const std::vector<double> right_offsets = {0, .04, .09, .09, 0};
    for (size_t i = 0; i < right_offsets.size(); ++i) {
      trajectory_msgs::msg::JointTrajectoryPoint point;
      point.time_from_start.nanosec = 100000000u * i;
      point.positions = {.4, 0, arm_joint + right_offsets[i], .5};
      point.velocities = point.accelerations = std::vector<double>(4, 0);
      saved.trajectory.points.push_back(point);
    }
    saved.segment_names = {"pour_above", "pour_sweep", "pour_hold", "pour_return_line"};
    saved.segment_end_times = {.1, .2, .3, .4};
    saved.hold_start = .2;
    saved.hold_end = .3;
    saved.settings = settings_snapshot({rclcpp::Parameter("pour.angle_deg", 125.0)});
    auto parameters = saved.to_parameters();
    parameters.emplace_back("pour_fixed.enabled", enabled);
    parameters.emplace_back("pour_fixed.speed_scale", .5);
    rclcpp::NodeOptions options;
    options.parameter_overrides(parameters);
    replay_node = std::make_shared<rclcpp::Node>(node->get_name() + std::string("_replay"), options);
    pour = std::make_unique<CupPourMotion>(robot, config, pc, *context, executor, scene, replay_node.get());
    replay_node->declare_parameter<double>("pour.angle_deg", live_angle);
    basket();
  }

  void start_replay(bool execute = true) {
    std::string reason;
    ASSERT_TRUE(pour->start("right", "cup", reason, execute)) << reason;
    pour->tick();
  }

  void expect_fallback(const std::string & cause) {
    run(*pour);
    ASSERT_TRUE(pour->result().sequence_completed) << pour->result().detail;
    EXPECT_NE(pour->result().detail.find("fixed trajectory not used (" + cause), std::string::npos)
        << pour->result().detail;
    ASSERT_FALSE(executor.steps.empty());
    EXPECT_EQ(executor.steps.front().name, "pour_above");
    EXPECT_EQ(executor.steps.back().name, "pour_return_line");
  }

  rclcpp::Node::SharedPtr replay_node;
  std::unique_ptr<CupPourMotion> pour;
};

TEST_F(CupFixedReplayFixture, DisabledKeepsTheOnlineSweep) {
  setup_replay(false);
  start_replay();
  run(*pour);
  EXPECT_EQ(executor.stored_calls, 0);
  ASSERT_TRUE(pour->result().sequence_completed) << pour->result().detail;
  EXPECT_NE(pour->result().detail.find("return: continuous"), std::string::npos);
}

TEST_F(CupFixedReplayFixture, UsesLiveSettingsAndIgnoresBasketYawAndZ) {
  setup_replay();
  auto observation = *context->basket();
  observation.pose.position.z += .01;
  observation.pose.orientation.z = 1;
  observation.pose.orientation.w = 0;
  context->observe_basket(observation);
  start_replay();
  ASSERT_EQ(executor.stored_calls, 1);
  ASSERT_EQ(executor.stored_steps.size(), 4u);
  EXPECT_EQ(executor.stored_steps[2].name, "pour_hold");
  EXPECT_EQ(executor.stored_path.point_steps, (std::vector<size_t>{0, 0, 1, 2, 3}));
  const auto & path = executor.stored_path.trajectory.joint_trajectory;
  ASSERT_EQ(path.points.size(), 5u);
  EXPECT_EQ(path.points.back().time_from_start.nanosec, 800000000u);
  EXPECT_DOUBLE_EQ(path.points[1].positions[0], arm_joint);
  EXPECT_DOUBLE_EQ(path.points[1].positions[2], arm_joint + .04);
  EXPECT_DOUBLE_EQ(path.points[1].positions[3], .8);
  EXPECT_FALSE(replay_node->has_parameter("pour_fixed.positions"));
  executor.current = {ExecutionState::Running, {}, "replaying", "pour_hold", "pour_sweep"};
  pour->tick();
  EXPECT_EQ(context->snapshot().phase, "pour_hold");
  EXPECT_EQ(pour->result().last_completed_step, "pour_sweep");
  executor.current = {ExecutionState::Succeeded, {}, {}, "pour_return_line", "pour_return_line"};
  pour->tick();
  ASSERT_TRUE(pour->result().sequence_completed) << pour->result().detail;
  EXPECT_EQ(context->snapshot().phase, "CUP_POUR_COMPLETE");
  EXPECT_NE(pour->result().detail.find("return: fixed trajectory"), std::string::npos);
  EXPECT_NE(pour->result().detail.find("speed_scale=0.5"), std::string::npos);
  EXPECT_TRUE(executor.steps.empty());
}

TEST_F(CupFixedReplayFixture, SettingMismatchFallsBackBeforeStarting) {
  setup_replay(true, 124);
  start_replay();
  EXPECT_EQ(executor.stored_calls, 0);
  expect_fallback("Settings mismatch: pour.angle_deg");
}

TEST_F(CupFixedReplayFixture, BasketBeyondThreeCentimetresFallsBack) {
  setup_replay();
  basket(.412 + .031);
  start_replay();
  EXPECT_EQ(executor.stored_calls, 0);
  expect_fallback("Basket XY distance");
}

TEST_F(CupFixedReplayFixture, StartRejectionFallsBack) {
  setup_replay();
  executor.accept_stored = false;
  start_replay();
  EXPECT_EQ(executor.stored_calls, 1);
  expect_fallback("stored start rejected");
}

TEST_F(CupFixedReplayFixture, FailureBeforeMotionFallsBackIfArmIsStillAtStart) {
  setup_replay();
  start_replay();
  ASSERT_EQ(executor.stored_calls, 1);
  executor.current = {ExecutionState::Failed, "PATH_PREPARATION_FAILED", "replay collision"};
  executor.current.retryable_before_motion = true;
  pour->tick();
  expect_fallback("replay collision");
}

TEST_F(CupFixedReplayFixture, FailureAfterDispatchDoesNotRetryEvenAtStart) {
  setup_replay();
  start_replay();
  ASSERT_EQ(executor.stored_calls, 1);
  executor.current = {ExecutionState::Failed, "EXECUTION_FAILED", "controller stopped"};
  executor.current.motion_sent = true;
  pour->tick();
  EXPECT_EQ(pour->result().state, "FAILED");
  EXPECT_NE(pour->result().detail.find("the cup may still be tilted over the basket"), std::string::npos);
  EXPECT_TRUE(executor.steps.empty());
}

TEST_F(CupFixedReplayFixture, PreMotionFailureDoesNotFallBackAfterStartPositionChanges) {
  setup_replay();
  start_replay();
  ASSERT_EQ(executor.stored_calls, 1);
  move_right_arm();
  executor.current = {ExecutionState::Failed, "PATH_PREPARATION_FAILED", "replay collision"};
  executor.current.retryable_before_motion = true;
  pour->tick();
  EXPECT_EQ(pour->result().state, "FAILED");
  EXPECT_TRUE(executor.steps.empty());
}

TEST_F(CupFixedReplayFixture, CancelIsForwardedAndDoesNotFallBack) {
  setup_replay();
  start_replay();
  ASSERT_EQ(executor.stored_calls, 1);
  pour->cancel();
  pour->tick();
  EXPECT_EQ(executor.cancels, 1);
  EXPECT_EQ(pour->result().state, "CANCELLED");
  EXPECT_TRUE(executor.steps.empty());
}

TEST_F(CupFixedReplayFixture, PreviewStillReportsTheSweepEndWithoutExecution) {
  setup_replay();
  const auto plan = expected_plan();
  ASSERT_TRUE(plan);
  start_replay(false);
  EXPECT_TRUE(pour->result().sequence_completed);
  EXPECT_EQ(executor.stored_calls, 0);
  EXPECT_TRUE(executor.steps.empty());
  const auto & target = pour->approach_target().pose;
  EXPECT_NEAR(target.position.x, plan->ends.front().position.x, 1e-6);
  EXPECT_NEAR(target.position.y, plan->ends.front().position.y, 1e-6);
  EXPECT_NEAR(target.position.z, plan->ends.front().position.z, 1e-6);
  EXPECT_NEAR(target.orientation.w, plan->ends.front().orientation.w, 1e-6);
}

TEST_F(ApproachFixture, PickCancelledBeforeOpeningSendsNothing) {
  tcp_for_refinement();
  initial_pose_at_zero();
  arm_joint = .1;
  feedback(0);
  PickCupConfig pc = test_pick_config();
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pick.start("left", "cup", reason, true));
  pick.tick();
  pick.cancel();
  pick.tick();
  EXPECT_EQ(pick.result().state, "CANCELLED");
  EXPECT_TRUE(executor.steps.empty());
}

TEST_F(ApproachFixture, PickCancelledDuringObservationDoesNotMoveTheArm) {
  tcp_for_refinement();
  initial_pose_at_zero();
  config.observation_timeout = 5;
  PickCupConfig pc = test_pick_config();
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  std::string reason;
  ASSERT_TRUE(pick.start("left", "cup", reason, true));
  for (int i = 0; i < 20 && context->snapshot().phase != "PICK_OBSERVE"; ++i) {
    feedback(0);
    complete();
    pick.tick();
  }
  ASSERT_EQ(context->snapshot().phase, "PICK_OBSERVE");
  pick.cancel();
  pick.tick();
  EXPECT_EQ(pick.result().state, "CANCELLED");
  ASSERT_EQ(executor.steps.size(), 1u);
  EXPECT_EQ(executor.steps[0].name, "PICK_OPEN");
  EXPECT_TRUE(scene.scenes.empty());
}

TEST_F(ApproachFixture, ActionDefaultsToPreviewAndRejectsConcurrentRequests) {
  config.observation_timeout = 5;
  HandoverMotion handover(robot, *context, executor);
  shoulder_for_pick();
  PickCupConfig pc = test_pick_config();
  PickCupMotion pick(robot, config, pc, *context, executor, scene);
  TaskManager manager(*node,
      *context,
      handover,
      {{"/approach_cup", *motion}, {"/refine_cup", *refinement}, {"/pick_cup", pick}});
  auto pick_client = rclcpp_action::create_client<action::ApproachCup>(node, "/pick_cup");
  auto client = rclcpp_action::create_client<action::ApproachCup>(node, "/approach_cup");
  auto refine_client = rclcpp_action::create_client<action::ApproachCup>(node, "/refine_cup");
  auto handover_client = rclcpp_action::create_client<action::Handover>(node, "/handover");
  auto until = [&](auto condition) {
    const auto start = Clock::now();
    while (elapsed(start) < 2) {
      feedback();
      ros.spin_some();
      if (condition()) {
        return true;
      }
      std::this_thread::sleep_for(5ms);
    }
    return false;
  };
  ASSERT_TRUE(until([&] {
    return client->action_server_is_ready() && handover_client->action_server_is_ready();
  }));
  action::ApproachCup::Goal goal;
  EXPECT_FALSE(goal.execute);
  goal.arm = "left";
  goal.cup_id = "cup";
  auto sent = client->async_send_goal(goal);
  ASSERT_TRUE(until([&] {
    return sent.wait_for(0s) == std::future_status::ready;
  }));
  auto handle = sent.get();
  ASSERT_TRUE(handle);
  EXPECT_FALSE(manager.can_shutdown());
  auto concurrent = client->async_send_goal(goal);
  ASSERT_TRUE(until([&] {
    return concurrent.wait_for(0s) == std::future_status::ready;
  }));
  EXPECT_FALSE(concurrent.get());
  auto refine_busy = refine_client->async_send_goal(goal);
  ASSERT_TRUE(until([&] {
    return refine_busy.wait_for(0s) == std::future_status::ready;
  }));
  EXPECT_FALSE(refine_busy.get());
  auto pick_busy = pick_client->async_send_goal(goal);
  ASSERT_TRUE(until([&] {
    return pick_busy.wait_for(0s) == std::future_status::ready;
  }));
  EXPECT_FALSE(pick_busy.get());
  action::Handover::Goal handover_goal;
  handover_goal.direction = "left_to_right";
  auto other = handover_client->async_send_goal(handover_goal);
  ASSERT_TRUE(until([&] {
    return other.wait_for(0s) == std::future_status::ready;
  }));
  EXPECT_FALSE(other.get());
  auto result = client->async_get_result(handle);
  ASSERT_TRUE(until([&] {
    observe("head");
    return result.wait_for(0s) == std::future_status::ready;
  }));
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_TRUE(executor.steps.empty());
  EXPECT_TRUE(scene.scenes.empty());
  EXPECT_TRUE(manager.can_shutdown());
  tcp_for_refinement();
  auto refine_sent = refine_client->async_send_goal(goal);
  ASSERT_TRUE(until([&] {
    return refine_sent.wait_for(0s) == std::future_status::ready;
  }));
  auto refine_handle = refine_sent.get();
  ASSERT_TRUE(refine_handle);
  EXPECT_TRUE(refinement->running());
  EXPECT_FALSE(motion->running());
  auto approach_busy = client->async_send_goal(goal);
  ASSERT_TRUE(until([&] {
    return approach_busy.wait_for(0s) == std::future_status::ready;
  }));
  EXPECT_FALSE(approach_busy.get());
  auto refine_result = refine_client->async_get_result(refine_handle);
  manager.request_shutdown();
  ASSERT_TRUE(until([&] {
    return refine_result.wait_for(0s) == std::future_status::ready;
  }));
  EXPECT_TRUE(manager.can_shutdown());
  EXPECT_TRUE(executor.steps.empty());
}

} // namespace
} // namespace demo_1f
