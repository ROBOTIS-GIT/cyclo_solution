#pragma once
#include "demo_1f/core/types.hpp"
#include <ffw_vision_msgs/action/pick_dynamixel.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace demo_1f {
class TaskManagerTestAccess;

// The dynamixel pick backend (/dynamixel_pick/execute and /release) seen from the demo: one
// request per goal, with its own identity, callbacks, cancel, hold/release and stop
// confirmation. Old requests stay until their final stop and release answer have arrived.
// Whether the demo still wants a request and what a pick means next stay with TaskManager.
class PickClient {
public:
  using Action = ffw_vision_msgs::action::PickDynamixel;
  using Handle = rclcpp_action::ClientGoalHandle<Action>;
  struct RequestId {
    std::uint64_t run;
    std::uint64_t request;
    bool operator==(const RequestId & other) const {
      return run == other.run && request == other.request;
    }
  };
  struct Request {
    explicit Request(RequestId value) : id(value) {}
    const RequestId id;
    bool pending{true}, goal_response_received{false}, result_received{false};
    bool dispatch_unknown{false};
    Handle::SharedPtr handle;
    Action::Feedback::ConstSharedPtr feedback;
    Action::Result::SharedPtr result;
    rclcpp_action::ResultCode result_code{rclcpp_action::ResultCode::UNKNOWN};
    bool cancel_wanted{false}, cancel_sent{false};
    bool hold_requested{false}, holding{false};
    bool release_wanted{false}, release_sent{false}, release_response_received{false};
    bool release_timed_out{false};
    std::string phase{"PICK_STARTING"}, release_error;
    std_srvs::srv::Trigger::Response::SharedPtr release_response;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture release_future;
    TimePoint sent_at{}, cancel_requested_at{}, release_sent_at{};
    // The demo's notes on this request; the client only clears early on cancel.
    bool owned{false}; // PICK_DYNAMIXEL has taken over this request.
    bool early{false}; // REFINE_CUP requested this pick before stage takeover.
    bool held_at_entry{false};
    bool grasp_checked{false};     // The grasp check of this pick was started.
    bool handover_prepared{false}; // LIFT feedback asked for the handover's first bundle.
    TimePoint stage_started_at{};
  };
  using RequestPtr = std::shared_ptr<Request>;
  struct Hooks {
    // false: an accepted goal is no longer wanted (another run, the demo stopping): cancel it.
    std::function<bool(const RequestPtr &)> wanted;
    // Run inside the feedback and result callbacks, after the request recorded them.
    std::function<void(const RequestPtr &, const Action::Feedback &)> feedback;
    std::function<void(const RequestPtr &)> result;
    // A stop or release the backend did not confirm.
    std::function<void(const std::string & code, const std::string & detail)> fault;
  };

  PickClient(rclcpp::Node & node, Hooks hooks);
  bool action_ready() const { return action_->action_server_is_ready(); }
  bool release_ready() const { return release_->service_is_ready(); }
  const RequestPtr & current() const { return current_; }
  void forget_current() { current_.reset(); } // It stays tracked until it has settled.
  bool in_flight() const;        // A goal still pending or running.
  bool action_unsettled() const; // ... or one without a confirmed final stop.
  bool release_pending() const;  // A release sent and not answered.
  bool unsettled() const { return action_unsettled() || release_pending(); }
  // Sends the goal for request, which becomes current; '' when sent, else why.
  std::string send(const RequestPtr & request, const Action::Goal & goal);
  void cancel(const RequestPtr & request);
  void cancel_all(); // The current request and every one still running or releasing.
  void maintain();   // Each tick: release answers and timeouts, then drop settled old requests.
  void tick_release(); // The current request: send its wanted release once it holds.

private:
  friend class TaskManagerTestAccess;
  void on_goal_response(const RequestPtr & request, Handle::SharedPtr handle);
  void on_feedback(const RequestPtr & request, Action::Feedback::ConstSharedPtr feedback);
  void on_result(const RequestPtr & request, const Handle::WrappedResult & result);
  void on_release_response(const RequestPtr & request,
      std_srvs::srv::Trigger::Response::SharedPtr response);
  void poll_release(const RequestPtr & request);

  rclcpp::Node & node_;
  Hooks hooks_;
  rclcpp_action::Client<Action>::SharedPtr action_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr release_;
  RequestPtr current_;
  std::vector<RequestPtr> requests_;
};
} // namespace demo_1f
