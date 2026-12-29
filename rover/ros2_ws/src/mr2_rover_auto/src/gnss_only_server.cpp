// gnss_only_server.cpp
//
// Skeleton: GnssOnly action server that delegates to Nav2's NavigateToPose.
// ROS 2 Humble style. Fill in the WGS84->map(ENU) conversion where marked.
//
// Adjust the include for your action package path (e.g., <my_pkg/action/gnss_only.hpp>).

#include <memory>
#include <thread>
#include <chrono>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include "mr2_action_interface/action/gnss_only.hpp"
#include "mr2_rover_auto/gps_to_map.hpp"
#include "mr2_rover_auto/nav2_goal.hpp"

using namespace std::chrono_literals;

class GnssOnlyServer : public rclcpp::Node
{
public:
  using GnssOnly      = mr2_action_interface::action::GnssOnly;
  using GoalHandleGO  = rclcpp_action::ServerGoalHandle<GnssOnly>;
  using NavToPose     = nav2_msgs::action::NavigateToPose;
  using NavGoalHandle = rclcpp_action::ClientGoalHandle<NavToPose>;

  GnssOnlyServer()
  : Node("gnss_only_server"), gps_conv_(this)
  {
    nav_action_client_ = rclcpp_action::create_client<NavToPose>(this, "navigate_to_pose");

    action_server_ = rclcpp_action::create_server<GnssOnly>(
      this,
      "gnss_only",
      std::bind(&GnssOnlyServer::handle_goal,      this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&GnssOnlyServer::handle_cancel,    this, std::placeholders::_1),
      std::bind(&GnssOnlyServer::handle_accepted,  this, std::placeholders::_1)
    );

    RCLCPP_INFO(get_logger(), "GnssOnly action server is up. Waiting for goals...");
  }

private:
  // ----- Action server handlers -----
  GpsConverter gps_conv_;
  rclcpp_action::GoalResponse handle_goal(
      const rclcpp_action::GoalUUID & /*uuid*/,
      std::shared_ptr<const GnssOnly::Goal> goal)
  {
    // Basic validation on lat/lon; you may add stricter checks.
    if (!std::isfinite(goal->target_latitude) || !std::isfinite(goal->target_longitude)) {
      RCLCPP_WARN(get_logger(), "Rejecting goal: non-finite lat/lon");
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandleGO> /*goal_handle*/)
  {
    RCLCPP_INFO(get_logger(), "Received request to cancel GnssOnly goal.");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandleGO> goal_handle)
  {
    // Execute on a new thread to avoid blocking the executor.
    std::thread{std::bind(&GnssOnlyServer::execute, this, std::placeholders::_1), goal_handle}.detach();
  }

  // ----- Execution: delegate to Nav2 NavigateToPose -----

  void execute(const std::shared_ptr<GoalHandleGO> goal_handle)
  {
    const auto goal     = goal_handle->get_goal();
    auto       feedback = std::make_shared<GnssOnly::Feedback>();
    auto       result   = std::make_shared<GnssOnly::Result>();

    RCLCPP_INFO(get_logger(),
                "GnssOnly: received lat=%.9f, lon=%.9f",
                goal->target_latitude, goal->target_longitude);

    // 1) Prepare the NavigateToPose goal
    NavToPose::Goal nav_goal;
    // - Convert (goal->target_latitude, goal->target_longitude) to map-frame PoseStamped.
    geometry_msgs::msg::PoseStamped target;
    if (!gps_conv_.to_map_pose(goal_handle->get_goal()->target_latitude,
                                goal_handle->get_goal()->target_longitude, target)) {
    result->navigation_result = 0; goal_handle->abort(result); return;
    }
    nav_goal.pose = target; // Use the converted map pose directly

    // 2) Ensure Nav2 action server is available
    if (!nav_action_client_->wait_for_action_server(5s)) {
      fail(goal_handle, mr2_rover_auto::kResultNavLost);
      return;
    }

    // 3) Send the goal. From here this thread alone ends our goal, with what Nav2 reported.
    feedback->bt_status = 1; // RUNNING
    goal_handle->publish_feedback(feedback);

    auto options = rclcpp_action::Client<NavToPose>::SendGoalOptions();
    options.feedback_callback =
      [goal_handle, feedback](NavGoalHandle::SharedPtr, const std::shared_ptr<const NavToPose::Feedback> &)
      {
        if (goal_handle->is_active()) {
          goal_handle->publish_feedback(feedback);
        }
      };

    mr2_rover_auto::Nav2Goal<NavToPose> nav_goal_run(nav_action_client_);
    const auto sent = nav_goal_run.send(nav_goal, options);
    if (sent != mr2_rover_auto::kResultSuccess) {
      fail(goal_handle, sent);
      return;
    }
    RCLCPP_INFO(get_logger(), "Nav2 NavigateToPose goal accepted.");

    while (rclcpp::ok()) {
      if (nav_goal_run.ended(50ms)) {
        finish(goal_handle, nav_goal_run.code());
        return;
      }
      if (goal_handle->is_canceling()) {
        RCLCPP_INFO(get_logger(), "Forwarding cancel to Nav2 NavigateToPose...");
        if (nav_goal_run.cancel_and_wait()) {
          finish(goal_handle, nav_goal_run.code());
        } else {
          fail(goal_handle, mr2_rover_auto::kResultNavCancelUnconfirmed);
        }
        return;
      }
      if (nav_goal_run.lost()) {
        fail(goal_handle, mr2_rover_auto::kResultNavLost);
        return;
      }
    }
  }

  void finish(const std::shared_ptr<GoalHandleGO> & goal_handle, rclcpp_action::ResultCode code)
  {
    auto result = std::make_shared<GnssOnly::Result>();
    if (code == rclcpp_action::ResultCode::SUCCEEDED) {
      RCLCPP_INFO(get_logger(), "Nav2 NavigateToPose succeeded.");
      result->navigation_result = mr2_rover_auto::kResultSuccess;
      goal_handle->succeed(result);
    } else if (goal_handle->is_canceling()) {
      RCLCPP_INFO(get_logger(), "Nav2 NavigateToPose canceled.");
      result->navigation_result = mr2_rover_auto::kResultFailed;
      goal_handle->canceled(result);
    } else {
      fail(goal_handle, mr2_rover_auto::kResultNavAborted);
    }
  }

  void fail(const std::shared_ptr<GoalHandleGO> & goal_handle, mr2_rover_auto::MissionResult reason)
  {
    RCLCPP_ERROR(get_logger(), "GnssOnly failed: %s", mr2_rover_auto::mission_result_text(reason));
    auto result = std::make_shared<GnssOnly::Result>();
    result->navigation_result = reason;
    goal_handle->abort(result);
  }

  // ----- Members -----
  rclcpp_action::Server<GnssOnly>::SharedPtr action_server_;
  rclcpp_action::Client<NavToPose>::SharedPtr nav_action_client_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GnssOnlyServer>());
  rclcpp::shutdown();
  return 0;
}
