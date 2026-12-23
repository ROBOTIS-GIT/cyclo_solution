#include "demo_1f/tasks/side_slot.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <map>
#include <memory>
#include <string>
#include <vector>

// Phase 5c: the side slot alone against a scripted port, without TaskManager.
namespace demo_1f {
namespace {
class Environment : public ::testing::Environment {
  void SetUp() override { int argc = 0; rclcpp::init(argc, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};
auto * environment = ::testing::AddGlobalTestEnvironment(new Environment);

class Port : public SideMotionPort {
public:
  ExecutionResult current;
  std::vector<std::string> started; // "" = the default return.
  std::map<std::string, std::string> arms{{"", "right"}, {"left_return", "left"},
      {"place_left_return", "left"}, {"cup_back_right_return", "right"},
      {"cup_right_return", "right"}};
  std::string running_arm{"right"};
  int cancels = 0;
  bool refuse = false, home = false;
  std::vector<std::string> passed;
  bool start(std::string & reason) override { return start_sequence("", reason); }
  bool start_sequence(const std::string & sequence, std::string & reason) override {
    if (refuse) {
      reason = "refused";
      return false;
    }
    started.push_back(sequence);
    running_arm = arms.at(sequence);
    current = {};
    current.state = ExecutionState::Running;
    return true;
  }
  void tick() override {}
  void cancel() override {
    ++cancels;
    current.state = ExecutionState::Cancelling;
  }
  ExecutionResult result() const override { return current; }
  std::string arm() const override { return "right"; }
  bool at_goal() const override { return home; }
  std::string active_arm() const override { return running_arm; }
  std::string sequence_arm(const std::string & sequence) const override {
    const auto found = arms.find(sequence);
    return found == arms.end() ? std::string() : found->second;
  }
  bool passed_step(const std::string & step) const override {
    return std::find(passed.begin(), passed.end(), step) != passed.end();
  }
  void end(ExecutionState state, bool before_motion = false) {
    current.state = state;
    current.code = "CODE";
    current.detail = "detail";
    current.retryable_before_motion = before_motion;
  }
};

class SideSlotTest : public ::testing::Test {
protected:
  void SetUp() override {
    node = std::make_shared<rclcpp::Node>("side_slot_test");
    slot = std::make_unique<SideSlot>(*node, &port, SideSlot::Hooks{
        [this] { return faulted; }, [] { return std::string("STOP_UNCONFIRMED"); },
        [this](const std::string & code, const std::string & detail) {
          latched.push_back(code + ": " + detail);
        }});
  }
  bool start(const std::string & sequence = {}) {
    std::string reason;
    const bool started = slot->start(reason, sequence);
    last_reason = reason;
    return started;
  }

  rclcpp::Node::SharedPtr node;
  Port port;
  std::unique_ptr<SideSlot> slot;
  bool faulted = false;
  std::vector<std::string> latched;
  std::string last_reason;
};

TEST_F(SideSlotTest, AFaultRefusesANewReturn) {
  faulted = true;
  EXPECT_FALSE(start());
  EXPECT_EQ(last_reason, "Fault latched (STOP_UNCONFIRMED): no new arm return");
  EXPECT_TRUE(port.started.empty());
}

TEST_F(SideSlotTest, ASequenceWithoutAnArmIsRefused) {
  EXPECT_FALSE(start("unknown"));
  EXPECT_EQ(last_reason, "Side sequence unknown has no arm");
}

TEST_F(SideSlotTest, ABusySlotKeepsTheSameArmAndRefusesTheOther) {
  ASSERT_TRUE(start());
  EXPECT_TRUE(start()); // A stage retry keeps the return already under way.
  EXPECT_FALSE(start("left_return"));
  EXPECT_EQ(last_reason, "Side slot busy with the right arm return");
  EXPECT_EQ(port.started, (std::vector<std::string>{""}));
}

TEST_F(SideSlotTest, ASuccessRecordsTheArmsTimeAndNoFailure) {
  ASSERT_TRUE(start());
  port.end(ExecutionState::Succeeded);
  EXPECT_FALSE(slot->watch());
  EXPECT_GE(slot->right_seconds, 0);
  EXPECT_LT(slot->left_seconds, 0);
  ASSERT_TRUE(start("left_return"));
  port.end(ExecutionState::Succeeded);
  slot->watch();
  EXPECT_GE(slot->left_seconds, 0);
  EXPECT_FALSE(slot->failure);
  EXPECT_FALSE(slot->watch()); // Watched once.
}

TEST_F(SideSlotTest, FailuresAreClassifiedByArmAndMotion) {
  ASSERT_TRUE(start("left_return"));
  port.end(ExecutionState::Failed, true); // Left, nothing moved: the left arm just stays.
  EXPECT_FALSE(slot->watch());
  EXPECT_FALSE(slot->failure);

  ASSERT_TRUE(start());
  port.end(ExecutionState::Failed, true);
  EXPECT_TRUE(slot->watch());
  ASSERT_TRUE(slot->failure);
  EXPECT_EQ(slot->failure->code, "SIDE_BEFORE_MOTION");
  EXPECT_TRUE(slot->failure->before_motion);
  EXPECT_EQ(slot->failure->detail, "right arm return CODE: detail");

  slot->stage_stop_sent = true; // The stage was stopped for that failure.
  ASSERT_TRUE(start("left_return")); // A new start clears the old failure and its stop.
  EXPECT_FALSE(slot->failure);
  EXPECT_FALSE(slot->stage_stop_sent);
  port.end(ExecutionState::Failed);
  EXPECT_TRUE(slot->watch());
  EXPECT_EQ(slot->failure->code, "SIDE_ARM_FAILED");
  EXPECT_TRUE(latched.empty());

  ASSERT_TRUE(start());
  port.end(ExecutionState::StopUnconfirmed);
  EXPECT_TRUE(slot->watch());
  EXPECT_EQ(slot->failure->code, "STOP_UNCONFIRMED");
  EXPECT_EQ(latched, (std::vector<std::string>{"STOP_UNCONFIRMED: right arm return CODE: detail"}));
}

TEST_F(SideSlotTest, AReturnCancelledHereIsNoFailureButAnUnconfirmedStopStillIs) {
  ASSERT_TRUE(start());
  slot->cancel();
  EXPECT_EQ(port.cancels, 1);
  port.end(ExecutionState::Cancelled);
  EXPECT_FALSE(slot->watch());
  EXPECT_FALSE(slot->failure);
  slot->cancel(); // Not active: nothing sent.
  EXPECT_EQ(port.cancels, 1);

  ASSERT_TRUE(start());
  slot->cancel();
  port.end(ExecutionState::StopUnconfirmed);
  EXPECT_TRUE(slot->watch());
  EXPECT_EQ(slot->failure->code, "STOP_UNCONFIRMED");
  EXPECT_EQ(latched.size(), 1u);
}

TEST_F(SideSlotTest, ARefusedStartLeavesNoReturnToWatch) {
  port.refuse = true;
  EXPECT_FALSE(start());
  EXPECT_EQ(last_reason, "refused");
  EXPECT_FALSE(slot->active());
  EXPECT_FALSE(slot->watch());
  EXPECT_FALSE(slot->request_left_return("left_return"));
}

TEST_F(SideSlotTest, ALeftReturnRequestStartsAtOnceOnAFreeSlot) {
  EXPECT_TRUE(slot->request_left_return("place_left_return"));
  EXPECT_FALSE(slot->left_deferred());
  EXPECT_EQ(port.started, (std::vector<std::string>{"place_left_return"}));
  EXPECT_TRUE(slot->left());
}

TEST_F(SideSlotTest, ALeftReturnRequestIsDeferredOnABusySlot) {
  ASSERT_TRUE(start());
  EXPECT_TRUE(slot->request_left_return("left_return"));
  EXPECT_TRUE(slot->left_deferred());
  EXPECT_EQ(port.started, (std::vector<std::string>{""})); // Not yet.
  slot->cancel(); // Stops the running return only.
  EXPECT_TRUE(slot->left_deferred());
  slot->cancel_deferred_left();
  EXPECT_FALSE(slot->left_deferred());
}

TEST_F(SideSlotTest, ARefusedLeftReturnRequestIsNotDeferred) {
  port.refuse = true;
  EXPECT_FALSE(slot->request_left_return("left_return"));
  EXPECT_FALSE(slot->left_deferred());
  port.refuse = false;
  slot->start_deferred_left(true); // Nothing left to start later.
  EXPECT_TRUE(port.started.empty());
}

TEST_F(SideSlotTest, ADeferredLeftReturnNeverReusesAnEarlierSequence) {
  ASSERT_TRUE(start());
  ASSERT_TRUE(slot->request_left_return("place_left_return")); // Dropped before it started.
  slot->cancel_deferred_left();
  ASSERT_TRUE(slot->request_left_return("left_return"));
  port.end(ExecutionState::Succeeded);
  slot->start_deferred_left(true);
  EXPECT_EQ(port.started, (std::vector<std::string>{"", "left_return"}));
  port.end(ExecutionState::Succeeded);
  ASSERT_TRUE(start());
  ASSERT_TRUE(slot->request_left_return("place_left_return")); // The other way round.
  port.end(ExecutionState::Succeeded);
  slot->start_deferred_left(true);
  EXPECT_EQ(port.started, (std::vector<std::string>{"", "left_return", "", "place_left_return"}));
}

TEST_F(SideSlotTest, ADeferredLeftReturnStartsOnlyAfterTheRightOneSucceeded) {
  ASSERT_TRUE(start());
  ASSERT_TRUE(slot->request_left_return("place_left_return"));
  slot->start_deferred_left(true); // Still running: waits.
  EXPECT_TRUE(slot->left_deferred());
  port.end(ExecutionState::Succeeded);
  slot->start_deferred_left(true);
  EXPECT_FALSE(slot->left_deferred());
  EXPECT_EQ(port.started, (std::vector<std::string>{"", "place_left_return"}));
  EXPECT_TRUE(slot->left());
}

TEST_F(SideSlotTest, ADeferredLeftReturnIsDroppedAfterAFailureAFaultOrAStop) {
  for (const int reason : {0, 1, 2}) {
    ASSERT_TRUE(start());
    ASSERT_TRUE(slot->request_left_return("left_return"));
    port.end(reason == 0 ? ExecutionState::Failed : ExecutionState::Succeeded);
    faulted = reason == 1;
    slot->start_deferred_left(reason != 2);
    EXPECT_FALSE(slot->left_deferred()) << reason;
    faulted = false;
  }
  EXPECT_EQ(port.started, (std::vector<std::string>{"", "", ""}));
}

TEST_F(SideSlotTest, OnlyCupBackRightReturnConfirmsItsCupExit) {
  port.passed = {"cup_exit"};
  ASSERT_TRUE(start());
  EXPECT_TRUE(slot->passed_step("cup_exit"));
  EXPECT_FALSE(slot->exit_confirmed());
  port.end(ExecutionState::Succeeded);
  ASSERT_TRUE(start("cup_back_right_return"));
  EXPECT_FALSE(slot->passed_step("giver_home"));
  EXPECT_TRUE(slot->passed_step("cup_exit"));
  EXPECT_TRUE(slot->exit_confirmed());
  port.end(ExecutionState::Succeeded);
  ASSERT_TRUE(start()); // A new start forgets it.
  EXPECT_FALSE(slot->exit_confirmed());
}

TEST_F(SideSlotTest, OnlyOneArmCupActionsOnTheOtherArmRunBesideAReturn) {
  EXPECT_FALSE(slot->blocks_cup("/pour_cup", "right")); // Nothing running.
  ASSERT_TRUE(start()); // Right return.
  EXPECT_FALSE(slot->blocks_cup("/approach_cup", "left"));
  EXPECT_TRUE(slot->blocks_cup("/approach_cup", "right"));
  EXPECT_TRUE(slot->blocks_cup("/place_cup", "both"));
  EXPECT_TRUE(slot->blocks_cup("/pour_cup", "left"));
}

TEST_F(SideSlotTest, ADeferredLeftReturnKeepsTheLeftArmFromCupActions) {
  ASSERT_TRUE(start()); // Right return.
  ASSERT_TRUE(slot->request_left_return("left_return"));
  for (const bool arrived : {false, true}) { // true: before the tick that starts the left return.
    SCOPED_TRACE(arrived);
    if (arrived) port.end(ExecutionState::Succeeded);
    EXPECT_TRUE(slot->blocks_cup("/approach_cup", "left"));
    EXPECT_TRUE(slot->blocks_cup("/place_cup", "both"));
    EXPECT_TRUE(slot->blocks_cup("/handover_cup", "left"));
    EXPECT_TRUE(slot->blocks_cup("/pour_cup", "right")); // Not a one-arm action.
    EXPECT_EQ(slot->blocks_cup("/pick_cup", "right"), !arrived); // As without a deferred return.
  }
  slot->watch();
  slot->cancel_deferred_left();
  EXPECT_FALSE(slot->blocks_cup("/approach_cup", "left"));
}

TEST_F(SideSlotTest, ACupReturnNeedsARightArmSequence) {
  std::string reason;
  EXPECT_TRUE(slot->cup_return_ready(reason)) << reason; // The port's default return.
  EXPECT_TRUE(slot->cup_return_ready(reason, "")) << reason;
  EXPECT_TRUE(slot->cup_return_ready(reason, "cup_back_right_return")) << reason;
  EXPECT_FALSE(slot->cup_return_ready(reason, "left_return"));
  EXPECT_EQ(reason, "Cup handover back requires a right-arm side sequence: left_return");
  slot->place_sequence = "place_left_return";
  EXPECT_FALSE(slot->start_place(reason));
  EXPECT_EQ(reason, "Independent cup return requires a configured right-arm side port running "
                    "place_left_return");
  EXPECT_TRUE(port.started.empty());
}

TEST_F(SideSlotTest, APlaceReturnWaitsForTheCupExitAndKeepsTheBackReturn) {
  std::string reason;
  ASSERT_TRUE(start("cup_back_right_return"));
  EXPECT_TRUE(slot->cup_return_ready(reason)); // Nothing sent yet.
  port.current.motion_sent = true;
  EXPECT_FALSE(slot->start_place(reason));
  EXPECT_EQ(reason, "Cup handover back has not confirmed cup_exit");
  EXPECT_TRUE(slot->cup_return_ready(reason, "cup_back_right_return")); // A new handover back.
  port.passed = {"cup_exit"};
  ASSERT_TRUE(slot->passed_step("cup_exit"));
  EXPECT_TRUE(slot->start_place(reason)); // Still running: kept.
  port.end(ExecutionState::Succeeded);
  port.home = true;
  EXPECT_TRUE(slot->start_place(reason)); // Already home: nothing to start.
  EXPECT_EQ(port.started, (std::vector<std::string>{"cup_back_right_return"}));
  port.home = false;
  slot->place_sequence = "cup_right_return";
  EXPECT_TRUE(slot->start_place(reason)); // Moved away since: a new return.
  EXPECT_EQ(port.started,
      (std::vector<std::string>{"cup_back_right_return", "cup_right_return"}));
}
} // namespace
} // namespace demo_1f
