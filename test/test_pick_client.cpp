#include "demo_1f/tasks/pick_client.hpp"
#include <gtest/gtest.h>
#include <chrono>
#include <thread>

namespace demo_1f {
// PickClient alone: a node, a fake pick backend and release service, no TaskManager.
class PickClientTestAccess {
public:
  static std::size_t tracked(const PickClient & client) { return client.requests_.size(); }
  static void release(PickClient & client, const PickClient::RequestPtr & request,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
    client.on_release_response(request, response);
  }
};

namespace {
using namespace std::chrono_literals;
using Pick = ffw_vision_msgs::action::PickDynamixel;
using Request = PickClient::Request;
using RequestPtr = PickClient::RequestPtr;

class Environment : public ::testing::Environment {
  void SetUp() override { int argc = 0; rclcpp::init(argc, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};
auto * environment = ::testing::AddGlobalTestEnvironment(new Environment);

class PickClientTest : public ::testing::Test {
protected:
  void SetUp() override {
    node = std::make_shared<rclcpp::Node>("pick_client_test");
    backend_node = std::make_shared<rclcpp::Node>("fake_pick_backend");
    server = rclcpp_action::create_server<Pick>(backend_node, "/dynamixel_pick/execute",
        [this](const auto &, auto) {
          return reject ? rclcpp_action::GoalResponse::REJECT :
                          rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](auto) {
          ++backend_cancels;
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](auto handle) { goals.push_back(handle); });
    release_service = backend_node->create_service<std_srvs::srv::Trigger>(
        "/dynamixel_pick/release",
        [this](const std::shared_ptr<rmw_request_id_t> header,
            const std_srvs::srv::Trigger::Request::SharedPtr) { release_headers.push_back(header); });
    client = std::make_unique<PickClient>(*node, PickClient::Hooks{
        [this](const RequestPtr &) { return wanted; },
        [](const RequestPtr &, const Pick::Feedback &) {},
        [this](const RequestPtr &) { ++results; },
        [this](const std::string & code, const std::string & detail) {
          faults.push_back(code + ": " + detail);
        },
        [this](const RequestPtr &) { ++cancelled; }});
    loop.add_node(node);
    loop.add_node(backend_node);
    for (int i = 0; i < 500 && !(client->action_ready() && client->release_ready()); ++i) pump();
    ASSERT_TRUE(client->action_ready() && client->release_ready());
  }
  void TearDown() override {
    // Every goal ends before the server goes, as the real backend does.
    for (const auto & goal : goals) {
      if (!goal->is_active()) continue;
      auto stopped = std::make_shared<Pick::Result>();
      stopped->stop_confirmed = true;
      if (goal->is_canceling()) goal->canceled(stopped); else goal->abort(stopped);
    }
    for (int i = 0; i < 20; ++i) pump();
  }
  void pump() {
    loop.spin_some();
    std::this_thread::sleep_for(1ms);
  }
  template <class Done>
  bool pump_until(Done done, int ticks = 2000) {
    for (int i = 0; i < ticks && !done(); ++i) pump();
    return done();
  }
  RequestPtr send() {
    const auto request = std::make_shared<Request>(PickClient::RequestId{1, ++next_id});
    request->sent_at = Clock::now();
    Pick::Goal goal;
    goal.execute = true;
    EXPECT_EQ(client->send(request, goal), "");
    return request;
  }
  void finish(std::size_t goal, bool success = true) {
    auto result = std::make_shared<Pick::Result>();
    result->success = success;
    result->stop_confirmed = true;
    if (goals[goal]->is_canceling()) goals[goal]->canceled(result);
    else if (success) goals[goal]->succeed(result);
    else goals[goal]->abort(result);
  }

  rclcpp::executors::SingleThreadedExecutor loop;
  rclcpp::Node::SharedPtr node, backend_node;
  rclcpp_action::Server<Pick>::SharedPtr server;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr release_service;
  std::vector<std::shared_ptr<rclcpp_action::ServerGoalHandle<Pick>>> goals;
  std::vector<std::shared_ptr<rmw_request_id_t>> release_headers;
  std::unique_ptr<PickClient> client;
  bool reject{false}, wanted{true};
  int backend_cancels{0}, results{0}, cancelled{0};
  std::vector<std::string> faults;
  std::uint64_t next_id{0};
};

TEST_F(PickClientTest, ARejectedGoalEndsStoppedWithoutAFault) {
  reject = true;
  const auto request = send();
  EXPECT_TRUE(client->in_flight()); // Pending until the goal response.
  ASSERT_TRUE(pump_until([&] { return request->result != nullptr; }));
  EXPECT_EQ(request->result->error_code, "PICK_REJECTED");
  EXPECT_TRUE(request->result->stop_confirmed);
  EXPECT_FALSE(request->handle);
  EXPECT_FALSE(client->in_flight());
  EXPECT_FALSE(client->unsettled());
  EXPECT_TRUE(faults.empty());
  EXPECT_EQ(cancelled, 0);
}

TEST_F(PickClientTest, AGoalCancelledBeforeItsAcceptanceIsCancelledOnceAccepted) {
  const auto request = send();
  client->cancel(request); // No handle yet: only remembered.
  EXPECT_TRUE(request->cancel_wanted);
  EXPECT_FALSE(request->cancel_sent);
  EXPECT_EQ(cancelled, 1);
  ASSERT_TRUE(pump_until([&] { return backend_cancels == 1; }));
  EXPECT_TRUE(request->cancel_sent);
  EXPECT_EQ(cancelled, 2); // Asked again for the handle the acceptance brought.
  finish(0);
  ASSERT_TRUE(pump_until([&] { return request->result != nullptr; }));
  EXPECT_EQ(request->result_code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_FALSE(request->result->success);
  EXPECT_FALSE(client->unsettled());
  EXPECT_TRUE(faults.empty());
}

TEST_F(PickClientTest, AnAcceptanceTheOwnerNoLongerWantsIsCancelled) {
  wanted = false;
  const auto request = send();
  ASSERT_TRUE(pump_until([&] { return backend_cancels == 1; }));
  EXPECT_TRUE(request->cancel_wanted);
  EXPECT_EQ(cancelled, 1);
  finish(0);
  ASSERT_TRUE(pump_until([&] { return request->result != nullptr; }));
  EXPECT_FALSE(client->unsettled());
}

TEST_F(PickClientTest, AnOlderRequestsAcceptanceIsCancelledAndTheNewOneKept) {
  const auto older = send();
  const auto newer = send(); // Current before the older goal's response arrives.
  EXPECT_EQ(client->current(), newer);
  ASSERT_TRUE(pump_until([&] { return goals.size() == 2 && older->handle && newer->handle; }));
  ASSERT_TRUE(pump_until([&] { return backend_cancels == 1; }));
  EXPECT_TRUE(older->cancel_wanted);
  EXPECT_FALSE(newer->cancel_wanted);
  finish(0);
  finish(1);
  ASSERT_TRUE(pump_until([&] { return older->result && newer->result; }));
  EXPECT_TRUE(newer->result->success);
  EXPECT_FALSE(older->result->success);
}

TEST_F(PickClientTest, ARefusedReleaseCancelsButOnlyAMissingAnswerFaults) {
  const auto refused = std::make_shared<Request>(PickClient::RequestId{1, 1});
  auto answer = std::make_shared<std_srvs::srv::Trigger::Response>();
  answer->success = false;
  answer->message = "busy";
  PickClientTestAccess::release(*client, refused, answer);
  EXPECT_TRUE(refused->release_response_received);
  EXPECT_EQ(refused->release_error, "Pick release refused: busy");
  EXPECT_TRUE(refused->cancel_wanted);
  EXPECT_TRUE(faults.empty());

  const auto missing = std::make_shared<Request>(PickClient::RequestId{1, 2});
  PickClientTestAccess::release(*client, missing, nullptr);
  EXPECT_FALSE(missing->release_response_received);
  EXPECT_EQ(missing->release_error, "Pick release refused: no response");
  EXPECT_TRUE(missing->cancel_wanted);
  EXPECT_EQ(faults, (std::vector<std::string>{"PICK_RELEASE_FAILED: Pick release refused: no response"}));
  EXPECT_EQ(cancelled, 2);
}

TEST_F(PickClientTest, AnUnansweredReleaseFaultsAfterFiveSecondsAndCancels) {
  const auto request = send();
  ASSERT_TRUE(pump_until([&] { return request->handle != nullptr; }));
  auto feedback = std::make_shared<Pick::Feedback>();
  feedback->phase = "PICK_HOLD";
  goals[0]->publish_feedback(feedback);
  ASSERT_TRUE(pump_until([&] { return request->holding; }));
  EXPECT_FALSE(client->tick_release()); // Not wanted yet.
  request->release_wanted = true;
  EXPECT_TRUE(client->tick_release());
  EXPECT_FALSE(client->tick_release()); // Sent once.
  EXPECT_TRUE(client->release_pending());
  ASSERT_TRUE(pump_until([&] { return release_headers.size() == 1; }));
  const auto sent = Clock::now();
  ASSERT_TRUE(pump_until([&] { client->maintain(); return !faults.empty(); }, 8000));
  EXPECT_GE(elapsed(sent), 4.5);
  EXPECT_EQ(faults, (std::vector<std::string>{"PICK_RELEASE_FAILED: Pick release unanswered for 5 s"}));
  EXPECT_TRUE(request->release_timed_out);
  EXPECT_TRUE(request->cancel_wanted);
  ASSERT_TRUE(pump_until([&] { return backend_cancels == 1; }));
  EXPECT_TRUE(client->release_pending()); // The service may still process it.
  std_srvs::srv::Trigger::Response late;
  late.success = true;
  release_service->send_response(*release_headers[0], late);
  ASSERT_TRUE(pump_until([&] { client->maintain(); return request->release_response_received; }));
  EXPECT_FALSE(client->release_pending());
  EXPECT_EQ(faults.size(), 1u);
  EXPECT_EQ(request->release_error, "Pick release unanswered for 5 s"); // Kept.
}

TEST_F(PickClientTest, MaintainDropsOnlySettledRequestsThatAreNotCurrent) {
  const auto done = send();
  ASSERT_TRUE(pump_until([&] { return goals.size() == 1 && done->handle; }));
  finish(0);
  ASSERT_TRUE(pump_until([&] { return done->result != nullptr; }));
  const auto releasing = send();
  ASSERT_TRUE(pump_until([&] { return goals.size() == 2 && releasing->handle; }));
  finish(1);
  ASSERT_TRUE(pump_until([&] { return releasing->result != nullptr; }));
  releasing->release_sent = true; // Answer still missing.
  const auto running = send();
  ASSERT_TRUE(pump_until([&] { return goals.size() == 3 && running->handle; }));
  EXPECT_EQ(PickClientTestAccess::tracked(*client), 3u);
  client->maintain();
  EXPECT_EQ(PickClientTestAccess::tracked(*client), 2u); // Only the settled old one went.
  releasing->release_response_received = true;
  client->maintain();
  EXPECT_EQ(PickClientTestAccess::tracked(*client), 1u);
  finish(2);
  ASSERT_TRUE(pump_until([&] { return running->result != nullptr; }));
  client->maintain();
  EXPECT_EQ(PickClientTestAccess::tracked(*client), 1u); // Current, though settled.
  client->forget_current();
  client->maintain();
  EXPECT_EQ(PickClientTestAccess::tracked(*client), 0u);
  EXPECT_EQ(results, 3);
}
} // namespace
} // namespace demo_1f
