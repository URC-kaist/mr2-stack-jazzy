#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <future>
#include <memory>

#include <rclcpp_action/rclcpp_action.hpp>

namespace mr2_rover_auto
{

// Values of GnssOnly.navigation_result and CoverVision.mission_result: 1 is success, anything else a failure.
enum MissionResult : int32_t
{
  kResultSuccess = 1,
  kResultFailed = 0,
  kResultNavRejected = -1,
  kResultNavNoResponse = -2,
  kResultNavAborted = -3,
  kResultNavCancelUnconfirmed = -4,
  kResultNavLost = -5,
  kResultNotFound = -6,
};

inline const char * mission_result_text(int32_t result)
{
  switch (result) {
    case kResultSuccess: return "succeeded";
    case kResultNavRejected: return "Nav2 rejected the goal";
    case kResultNavNoResponse: return "Nav2 did not answer the goal";
    case kResultNavAborted: return "Nav2 could not reach the goal";
    case kResultNavCancelUnconfirmed: return "Nav2 did not confirm the cancel";
    case kResultNavLost: return "Nav2 stopped responding";
    case kResultNotFound: return "searched the area and found nothing";
    default: return "failed";
  }
}

// One Nav2 goal, followed from a worker thread until Nav2 reports how it ended.
// The node must be spinning in another thread.
template<typename ActionT>
class Nav2Goal
{
public:
  using Client = rclcpp_action::Client<ActionT>;
  using Handle = rclcpp_action::ClientGoalHandle<ActionT>;
  using Options = typename Client::SendGoalOptions;

  explicit Nav2Goal(typename Client::SharedPtr client)
  : client_(std::move(client)) {}

  // Returns kResultSuccess once Nav2 has accepted the goal, else the reason it did not.
  MissionResult send(const typename ActionT::Goal & goal, Options options = Options())
  {
    // If Nav2 accepts after we stopped waiting, cancel it: nobody is following that goal any more.
    auto gave_up = std::make_shared<std::atomic<bool>>(false);
    options.goal_response_callback =
      [client = client_, gave_up](typename Handle::SharedPtr handle) {
        if (handle && gave_up->load()) {
          request_cancel(client, handle);
        }
      };

    auto handle_future = client_->async_send_goal(goal, options);
    if (handle_future.wait_for(kResponseTimeout) != std::future_status::ready) {
      gave_up->store(true);
      if (handle_future.wait_for(std::chrono::seconds(0)) == std::future_status::ready && handle_future.get()) {
        request_cancel(client_, handle_future.get());
      }
      return kResultNavNoResponse;
    }
    handle_ = handle_future.get();
    if (!handle_) {
      return kResultNavRejected;
    }
    result_future_ = client_->async_get_result(handle_);
    last_seen_ = std::chrono::steady_clock::now();
    return kResultSuccess;
  }

  bool ended(std::chrono::milliseconds wait)
  {
    return result_future_.wait_for(wait) == std::future_status::ready;
  }

  // Only valid once ended().
  rclcpp_action::ResultCode code() const {return result_future_.get().code;}

  // Nav2 refuses the next navigator until this goal has really ended, so wait for its result.
  bool cancel_and_wait()
  {
    request_cancel(client_, handle_);
    return ended(kResponseTimeout);
  }

  // True once Nav2's action server has been gone for a while: its result will never come.
  bool lost()
  {
    const auto now = std::chrono::steady_clock::now();
    if (client_->action_server_is_ready()) {
      last_seen_ = now;
    }
    return now - last_seen_ > kServerLostTimeout;
  }

private:
  static constexpr std::chrono::milliseconds kResponseTimeout{5000};
  static constexpr std::chrono::milliseconds kServerLostTimeout{2000};

  static void request_cancel(const typename Client::SharedPtr & client, const typename Handle::SharedPtr & handle)
  {
    try {
      client->async_cancel_goal(handle);
    } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
      // Already ended; its result is on the way.
    }
  }

  typename Client::SharedPtr client_;
  typename Handle::SharedPtr handle_;
  std::shared_future<typename Handle::WrappedResult> result_future_;
  std::chrono::steady_clock::time_point last_seen_;
};

}  // namespace mr2_rover_auto
