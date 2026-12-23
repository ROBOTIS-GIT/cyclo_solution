#include "demo_1f/tasks/grasp_checker.hpp"
#include <gtest/gtest.h>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <thread>
#include <vector>

// Phase 5b: GraspChecker alone against a fake check_grasp service, without TaskManager.
namespace demo_1f {
namespace {
using namespace std::chrono_literals;
using Check = GraspChecker::CheckGrasp;

class Environment : public ::testing::Environment {
  void SetUp() override { int argc = 0; rclcpp::init(argc, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};
auto * environment = ::testing::AddGlobalTestEnvironment(new Environment);

class GraspCheckerTest : public ::testing::Test {
protected:
  void SetUp() override {
    node = std::make_shared<rclcpp::Node>("grasp_checker_test");
    backend = std::make_shared<rclcpp::Node>("grasp_checker_backend");
    ArmConfig right;
    right.name = "right";
    right.gripper_joint = "right_grip";
    config.arms["right"] = right;
    context = std::make_unique<RobotContext>(*node, config);
    service = backend->create_service<Check>("/ffw_grasp/right_wrist/check_grasp",
        [this](const std::shared_ptr<rmw_request_id_t> header, const Check::Request::SharedPtr request) {
          requests.push_back(*request);
          if (hold) {
            held.push_back(header);
            return;
          }
          Check::Response response;
          response.measured = measured;
          response.near = .9;
          response.valid = 1.;
          service->send_response(*header, response);
        });
    loop.add_node(node);
    loop.add_node(backend);
    checker = std::make_unique<GraspChecker>(*node, *context);
    for (int i = 0; i < 500 && !service_ready(); ++i) pump();
    ASSERT_TRUE(service_ready());
  }
  bool service_ready() {
    auto probe = node->create_client<Check>("/ffw_grasp/right_wrist/check_grasp");
    return probe->service_is_ready();
  }
  void gripper(double angle) {
    sensor_msgs::msg::JointState joints;
    joints.header.stamp = node->now();
    joints.name = {"right_grip"};
    joints.position = {angle};
    context->observe_joints(joints);
  }
  void pump() {
    loop.spin_some();
    std::this_thread::sleep_for(1ms);
  }
  // Ticks as TaskManager does (every pump) until the check ends or 3 s pass.
  void run() {
    const auto end = std::chrono::steady_clock::now() + 3s;
    while (checker->checking() && std::chrono::steady_clock::now() < end) {
      gripper(angle);
      checker->tick();
      pump();
    }
  }

  Config config;
  rclcpp::Node::SharedPtr node, backend;
  std::unique_ptr<RobotContext> context;
  rclcpp::Service<Check>::SharedPtr service;
  rclcpp::executors::SingleThreadedExecutor loop;
  std::unique_ptr<GraspChecker> checker;
  std::vector<Check::Request> requests;
  std::vector<std::shared_ptr<rmw_request_id_t>> held;
  bool hold = false, measured = true;
  double angle = .5; // Open enough to ask the wrist depth.
};

TEST_F(GraspCheckerTest, NoAnswerWithinTheTimeoutIsUnknownAfterOneRequest) {
  hold = true;
  const auto started = std::chrono::steady_clock::now();
  checker->start();
  run();
  EXPECT_FALSE(checker->checking());
  EXPECT_EQ(checker->last(), GraspState::Unknown);
  EXPECT_GE(std::chrono::steady_clock::now() - started, 1s); // demo.grasp_check.timeout
  EXPECT_EQ(requests.size(), 1u); // An open request is never sent twice.
}

TEST_F(GraspCheckerTest, UnmeasuredAnswersAreAskedAgainAtMostEvery50ms) {
  measured = false;
  checker->start();
  run();
  EXPECT_EQ(checker->last(), GraspState::Unknown);
  EXPECT_GE(requests.size(), 5u);
  EXPECT_LE(requests.size(), 21u); // 1 s / 0.05 s, plus the first.
}

TEST_F(GraspCheckerTest, EveryRequestAsksForFramesFromTheCheckStart) {
  measured = false;
  const auto start = node->now();
  checker->start();
  std::this_thread::sleep_for(150ms);
  run();
  ASSERT_GE(requests.size(), 2u);
  for (const auto & request : requests) {
    EXPECT_LT((rclcpp::Time(request.not_before) - start).seconds(), .1);
  }
}

TEST_F(GraspCheckerTest, StartForgetsTheLastResult) {
  angle = 1.; // Closed: empty without asking.
  checker->start();
  run();
  EXPECT_EQ(checker->last(), GraspState::Empty);
  EXPECT_TRUE(requests.empty());
  checker->start();
  EXPECT_TRUE(checker->checking());
  EXPECT_FALSE(checker->last());
}

TEST_F(GraspCheckerTest, ADroppedCheckEndsWithoutAResult) {
  hold = true;
  checker->start();
  for (int i = 0; i < 500 && held.empty(); ++i) {
    gripper(angle);
    checker->tick();
    pump();
  }
  ASSERT_EQ(held.size(), 1u);
  checker->drop();
  EXPECT_FALSE(checker->checking());
  Check::Response late;
  late.measured = true;
  late.near = .9;
  late.valid = 1.;
  service->send_response(*held[0], late);
  for (int i = 0; i < 50; ++i) {
    checker->tick();
    pump();
  }
  EXPECT_FALSE(checker->last());
}

TEST(GraspCheckerParameters, AnOutOfRangeValueIsRejected) {
  auto node = std::make_shared<rclcpp::Node>("grasp_checker_parameters",
      rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("demo.grasp_check.min_near", 1.5)}));
  Config config;
  RobotContext context(*node, config);
  EXPECT_THROW(GraspChecker(*node, context), std::invalid_argument);
}
} // namespace
} // namespace demo_1f
