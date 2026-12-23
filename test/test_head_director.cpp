#include "demo_1f/tasks/head_director.hpp"
#include <gtest/gtest.h>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

// Phase 5a: HeadDirector alone, without TaskManager.
namespace demo_1f {
namespace {
class Environment : public ::testing::Environment {
  void SetUp() override { int argc = 0; rclcpp::init(argc, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};
auto * environment = ::testing::AddGlobalTestEnvironment(new Environment);

class Port : public HeadCommandPort {
public:
  std::vector<std::string> commands; // Every send attempt, in order.
  int cancels = 0;
  bool refuse = false;
  bool command(const std::string & name) override {
    commands.push_back(name);
    return !refuse;
  }
  void cancel() override { ++cancels; }
};

class HeadDirectorTest : public ::testing::Test {
protected:
  std::unique_ptr<HeadDirector> make(std::vector<rclcpp::Parameter> poses = {
      rclcpp::Parameter("demo.head_poses.look_right",
          std::vector<std::string>{"PICK_DYNAMIXEL", "POUR_CUP/POUR_TILT"}),
      rclcpp::Parameter("demo.head_poses.look_left", std::vector<std::string>{"APPROACH_CUP"})}) {
    node = std::make_shared<rclcpp::Node>(
        "head_director_test", rclcpp::NodeOptions().parameter_overrides(poses));
    context = std::make_unique<RobotContext>(*node, config);
    return std::make_unique<HeadDirector>(*node, *context, &port, [this] { return faulted; });
  }
  void head_velocity(double velocity) {
    sensor_msgs::msg::JointState joints;
    joints.header.stamp = node->now();
    joints.name = {"head_joint2"};
    joints.position = {0};
    joints.velocity = {velocity};
    context->observe_joints(joints);
  }

  Config config;
  Port port;
  bool faulted = false;
  rclcpp::Node::SharedPtr node;
  std::unique_ptr<RobotContext> context;
};

TEST_F(HeadDirectorTest, ListedTasksGetTheirPoseAndOthersLookMiddle) {
  auto head = make();
  head->command("PICK_DYNAMIXEL");
  head->command("APPROACH_CUP");
  head->command("HANDOVER");
  EXPECT_EQ(port.commands, (std::vector<std::string>{"look_right", "look_left", "look_middle"}));
}

TEST_F(HeadDirectorTest, ATaskUnderTwoPosesIsRejected) {
  EXPECT_THROW(make({rclcpp::Parameter("demo.head_poses.look_right", std::vector<std::string>{"X"}),
                   rclcpp::Parameter("demo.head_poses.look_left", std::vector<std::string>{"X"})}),
      std::invalid_argument);
}

TEST_F(HeadDirectorTest, ThePoseSentLastIsSkippedAndARefusalIsTriedAgain) {
  auto head = make();
  head->command("PICK_DYNAMIXEL");
  head->command("PICK_DYNAMIXEL");
  EXPECT_EQ(port.commands.size(), 1u);
  port.refuse = true;
  head->command("APPROACH_CUP");
  head->command("APPROACH_CUP"); // Not sent the first time: tried again.
  EXPECT_EQ(port.commands, (std::vector<std::string>{"look_right", "look_left", "look_left"}));
}

TEST_F(HeadDirectorTest, AFaultSendsNothing) {
  auto head = make();
  faulted = true;
  head->command("PICK_DYNAMIXEL");
  head->command_at_phase(Stage::PourCup, "POUR_TILT");
  EXPECT_TRUE(port.commands.empty());
}

TEST_F(HeadDirectorTest, APhaseCommandsOnlyListedKeysOncePerStageRun) {
  auto head = make();
  head->command_at_phase(Stage::PourCup, "POUR_ABOVE"); // Not listed: nothing.
  head->command_at_phase(Stage::PourCup, "POUR_TILT");
  head->cancel(); // The pose is unknown now, yet the same phase entry does not retry.
  head->command_at_phase(Stage::PourCup, "POUR_TILT");
  EXPECT_EQ(port.commands, (std::vector<std::string>{"look_right"}));
  head->new_stage_run();
  head->command_at_phase(Stage::PourCup, "POUR_TILT");
  EXPECT_EQ(port.commands, (std::vector<std::string>{"look_right", "look_right"}));
}

TEST_F(HeadDirectorTest, CancelForgetsThePoseAndAtPoseRemembersOne) {
  auto head = make();
  head->command("PICK_DYNAMIXEL");
  head->cancel();
  head->command("PICK_DYNAMIXEL");
  EXPECT_EQ(port.cancels, 1);
  EXPECT_EQ(port.commands.size(), 2u);
  head->at_pose("look_middle"); // The initial sequence left it there.
  head->command("HANDOVER");
  EXPECT_EQ(port.commands.size(), 2u);
}

TEST_F(HeadDirectorTest, OnlyInitialStagesWaitForATurningHeadAndCancelItOnce) {
  auto head = make();
  head_velocity(.1);
  EXPECT_FALSE(head->settling(Stage::ApproachCup));
  EXPECT_TRUE(head->settling(Stage::InitializeRobot));
  EXPECT_TRUE(head->settling(Stage::InitializeRobot));
  EXPECT_EQ(port.cancels, 1);
  head_velocity(0);
  EXPECT_FALSE(head->settling(Stage::InitializeRobot));
  head_velocity(.1); // A new wait cancels again.
  EXPECT_TRUE(head->settling(Stage::ReturnInitial));
  EXPECT_EQ(port.cancels, 2);
}
} // namespace
} // namespace demo_1f
