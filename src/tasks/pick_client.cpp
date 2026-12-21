#include "demo_1f/tasks/pick_client.hpp"
#include <algorithm>
#include <utility>

namespace demo_1f {
PickClient::PickClient(rclcpp::Node & node, Hooks hooks)
    : node_(node), hooks_(std::move(hooks)),
      action_(rclcpp_action::create_client<Action>(&node, "/dynamixel_pick/execute")),
      release_(node.create_client<std_srvs::srv::Trigger>("/dynamixel_pick/release")) {}

bool PickClient::in_flight() const {
  return std::any_of(requests_.begin(), requests_.end(), [](const auto & request) {
    return request->pending || request->handle;
  });
}

bool PickClient::action_unsettled() const {
  return in_flight() || std::any_of(requests_.begin(), requests_.end(),
      [](const auto & request) {
        return request->dispatch_unknown || !request->result || !request->result->stop_confirmed;
      });
}

bool PickClient::release_pending() const {
  return std::any_of(requests_.begin(), requests_.end(), [](const auto & request) {
    return request->release_sent && !request->release_response_received;
  });
}

void PickClient::maintain() {
  for (const auto & request : requests_) {
    poll_release(request);
  }
  requests_.erase(std::remove_if(requests_.begin(), requests_.end(),
      [this](const auto & request) {
        return request != current_ && !request->pending && !request->handle &&
            !request->dispatch_unknown && request->result && request->result->stop_confirmed &&
            (!request->release_sent || request->release_response_received) &&
            !request->release_future.valid();
      }), requests_.end());
}

std::string PickClient::send(const RequestPtr & request, const Action::Goal & goal) {
  current_ = request;
  requests_.push_back(request);
  rclcpp_action::Client<Action>::SendGoalOptions options;
  options.goal_response_callback = [this, request](Handle::SharedPtr handle) {
    on_goal_response(request, handle);
  };
  options.feedback_callback = [this, request](Handle::SharedPtr,
      const std::shared_ptr<const Action::Feedback> feedback) {
    on_feedback(request, feedback);
  };
  options.result_callback = [this, request](const Handle::WrappedResult & result) {
    on_result(request, result);
  };
  try {
    action_->async_send_goal(goal, options);
  } catch (const std::exception & error) {
    request->pending = request->early = false;
    request->dispatch_unknown = true;
    hooks_.fault("STOP_UNCONFIRMED", std::string("Pick dispatch outcome unknown: ") + error.what());
    return error.what();
  }
  return {};
}

void PickClient::on_goal_response(const RequestPtr & request, Handle::SharedPtr handle) {
  if (request->goal_response_received) return;
  request->goal_response_received = true;
  request->pending = false;
  if (request->result_received) return;
  request->handle = handle;
  if (!handle) {
    request->dispatch_unknown = false;
    request->result_received = true;
    request->result = std::make_shared<Action::Result>();
    request->result->stop_confirmed = true;
    request->result->error_code = "PICK_REJECTED";
    request->result->message = "Pick backend rejected request";
  } else if (request != current_ || request->cancel_wanted || !hooks_.wanted(request)) {
    cancel(request);
  }
}

void PickClient::on_feedback(const RequestPtr & request,
    Action::Feedback::ConstSharedPtr feedback) {
  if (request->result_received || !feedback) return;
  request->feedback = feedback;
  request->holding = request->holding || feedback->phase == "PICK_HOLD";
  request->phase = feedback->phase;
  hooks_.feedback(request, *feedback);
}

void PickClient::on_result(const RequestPtr & request, const Handle::WrappedResult & result) {
  if (request->result_received) return;
  request->result_received = true;
  request->handle.reset();
  request->pending = request->dispatch_unknown = request->holding = false;
  request->result_code = result.code;
  if (!result.result) {
    request->result = std::make_shared<Action::Result>();
    request->result->error_code = "STOP_UNCONFIRMED";
    request->result->message = "Pick backend returned no result";
  } else {
    request->result = std::make_shared<Action::Result>(*result.result);
    if (result.code != rclcpp_action::ResultCode::SUCCEEDED) request->result->success = false;
  }
  if (!request->result->stop_confirmed) {
    hooks_.fault("STOP_UNCONFIRMED", "Pick request ended without a confirmed stop: " +
        request->result->message);
  }
  hooks_.result(request);
}

void PickClient::cancel(const RequestPtr & request) {
  if (!request->cancel_wanted) request->cancel_requested_at = Clock::now();
  request->cancel_wanted = true; // Acceptance after cancellation still cancels this request's handle.
  request->early = request->release_wanted = false;
  if (request->handle && !request->cancel_sent) {
    request->cancel_sent = true;
    action_->async_cancel_goal(request->handle);
  }
}

void PickClient::cancel_all() {
  for (const auto & request : requests_) {
    if (request == current_ || request->pending || request->handle || request->dispatch_unknown ||
        (request->release_sent && !request->release_response_received))
      cancel(request);
  }
}

void PickClient::on_release_response(const RequestPtr & request,
    std_srvs::srv::Trigger::Response::SharedPtr response) {
  if (request->release_response_received) return;
  request->release_response_received = static_cast<bool>(response);
  request->release_response = response;
  if (!response || !response->success) {
    if (!request->release_timed_out) {
      request->release_error = "Pick release refused: " +
          (response ? response->message : std::string("no response"));
    }
    if (!response) hooks_.fault("PICK_RELEASE_FAILED", request->release_error);
    cancel(request);
  }
}

void PickClient::poll_release(const RequestPtr & request) {
  if (!request->release_future.valid()) return;
  if (request->release_future.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
    const auto response = request->release_future.get();
    request->release_future = {};
    on_release_response(request, response);
  } else if (!request->release_timed_out && elapsed(request->release_sent_at) > 5.0) {
    // A local timeout does not cancel remote service processing or its future response.
    request->release_timed_out = true;
    request->release_error = "Pick release unanswered for 5 s";
    hooks_.fault("PICK_RELEASE_FAILED", request->release_error);
    cancel(request);
  }
}

void PickClient::tick_release() {
  const auto request = current_;
  if (!request) return;
  if (request->release_future.valid()) {
    poll_release(request);
    return;
  }
  if (!request->release_wanted || !request->holding || !request->handle ||
      request->cancel_wanted) return;
  request->release_wanted = false;
  request->release_sent = true;
  request->release_sent_at = Clock::now();
  RCLCPP_INFO(node_.get_logger(),
      "Prepared pick: released %.1f s after sending; %s when PICK_DYNAMIXEL began",
      elapsed(request->sent_at), request->held_at_entry ? "already holding" : "still planning");
  request->release_future = release_->async_send_request(
      std::make_shared<std_srvs::srv::Trigger::Request>()).future.share();
}
} // namespace demo_1f
