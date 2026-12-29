#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>

#include <nav2_msgs/srv/clear_entire_costmap.hpp>
#include <mr2_rover_auto/srv/crop_map.hpp>

#include <mr2_action_interface/action/gnss_only.hpp>
#include <mr2_action_interface/action/cover_vision.hpp>
#include <mr2_action_interface/msg/mission_list.hpp>
#include <mr2_action_interface/msg/mission_control.hpp>
#include <mr2_action_interface/msg/mission_status.hpp>

#include "mr2_rover_auto/nav2_goal.hpp"

#include <cstdint>
#include <chrono>
#include <cmath>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

class MissionMaster : public rclcpp::Node
{
public:
  MissionMaster()
  : Node("mission_master")
  {
    mission_list_topic_ = this->declare_parameter<std::string>("mission_list_topic", "mission_list");
    mission_control_topic_ = this->declare_parameter<std::string>("mission_control_topic", "mission_control");
    status_topic_ = this->declare_parameter<std::string>("status_topic", "mission_status");

    gnss_action_name_ = this->declare_parameter<std::string>("gnss_action_name", "gnss_only");
    cover_action_name_ = this->declare_parameter<std::string>("cover_action_name", "cover_vision");

    arrival_delay_sec_ = this->declare_parameter<double>("arrival_delay_sec", 10.0);

    clear_global_costmap_service_ = this->declare_parameter<std::string>(
      "clear_global_costmap_service",
      "global_costmap/clear_entirely_global_costmap");
    clear_local_costmap_service_ = this->declare_parameter<std::string>(
      "clear_local_costmap_service",
      "local_costmap/clear_entirely_local_costmap");
    map_cropper_service_ = this->declare_parameter<std::string>(
      "map_cropper_service",
      "/map_cropper/crop_map");
    map_cropper_wait_timeout_sec_ = this->declare_parameter<double>(
      "map_cropper_wait_timeout_sec",
      2.0);
    map_cropper_response_timeout_sec_ = this->declare_parameter<double>(
      "map_cropper_response_timeout_sec",
      15.0);

    nav_reject_retries_ = this->declare_parameter<int>("nav_reject_retries", 3);
    nav_reject_retry_delay_sec_ = this->declare_parameter<double>("nav_reject_retry_delay_sec", 2.0);

    gnss_client_ = rclcpp_action::create_client<GnssOnly>(this, gnss_action_name_);
    cover_client_ = rclcpp_action::create_client<CoverVision>(this, cover_action_name_);

    clear_global_client_ =
      this->create_client<nav2_msgs::srv::ClearEntireCostmap>(clear_global_costmap_service_);
    clear_local_client_ =
      this->create_client<nav2_msgs::srv::ClearEntireCostmap>(clear_local_costmap_service_);
    map_cropper_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    map_cropper_client_ = this->create_client<mr2_rover_auto::srv::CropMap>(
      map_cropper_service_, rmw_qos_profile_services_default, map_cropper_group_);

    mission_list_sub_ = this->create_subscription<MissionList>(
      mission_list_topic_, 10,
      std::bind(&MissionMaster::on_mission_list, this, std::placeholders::_1));

    mission_control_sub_ = this->create_subscription<MissionControl>(
      mission_control_topic_, 10,
      std::bind(&MissionMaster::on_mission_control, this, std::placeholders::_1));

    status_pub_ = this->create_publisher<MissionStatus>(status_topic_, 10);
    status_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(500),
      std::bind(&MissionMaster::on_timer, this));

    RCLCPP_INFO(get_logger(), "Mission Master ready");
  }

private:
  using GnssOnly = mr2_action_interface::action::GnssOnly;
  using CoverVision = mr2_action_interface::action::CoverVision;
  using MissionList = mr2_action_interface::msg::MissionList;
  using MissionControl = mr2_action_interface::msg::MissionControl;
  using MissionStatus = mr2_action_interface::msg::MissionStatus;
  using MissionSpec = mr2_action_interface::msg::MissionSpec;

  enum MissionType : uint8_t {
    MISSION_UNKNOWN = 0,
    MISSION_GNSS_ONLY = 1,
    MISSION_COVER_VISION = 2
  };

  enum MissionState : uint8_t {
    STATE_IDLE = 0,
    STATE_RUNNING = 1,
    STATE_PAUSED = 2,
    STATE_COMPLETED = 3,
    STATE_FAILED = 4
  };

  enum ControlCommand : uint8_t {
    CMD_NOOP = 0,
    CMD_PAUSE = 1,
    CMD_RESUME = 2,
    CMD_ABORT = 3
  };

  using Clock = std::chrono::steady_clock;
  static constexpr std::chrono::seconds kGoalEndTimeout{10};
  static constexpr std::chrono::seconds kServerLostTimeout{3};

  static bool is_via_point(const MissionSpec & spec)
  {
    return spec.waypoint_count == 1;
  }

  // ---- Commands ----
  // Every command is checked against the state and the mission it names before it acts.

  void on_mission_list(const MissionList::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    missions_ = msg->missions;
    current_index_ = 0;
    retries_ = 0;
    list_replaced_ = goal_live_;
    last_detail_.clear();

    if (state_ == STATE_PAUSED || aborted_) {
      stop_goal_locked();
      state_ = STATE_PAUSED;
      show_next_mission_locked();
      last_detail_ = aborted_ ? "New list after an abort: send Resume to start" : "New list: send Resume to start";
      return;
    }
    state_ = STATE_RUNNING;
    start_next_locked();
  }

  void on_mission_control(const MissionControl::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (msg->clear_costmap) {
      clear_costmaps_locked();
    }

    // Abort always applies, whatever mission it names.
    if (msg->command == CMD_ABORT) {
      aborted_ = true;
      stop_goal_locked();
      cancel_arrival_delay_locked();
      missions_.clear();
      current_index_ = 0;
      state_ = STATE_FAILED;
      last_detail_ = "Mission abort requested";
      return;
    }

    if (msg->command != CMD_PAUSE && msg->command != CMD_RESUME) {
      return;
    }
    if (!is_current_mission_locked(msg->mission_id)) {
      last_detail_ = std::string(msg->command == CMD_PAUSE ? "Pause" : "Resume") +
        " ignored: mission " + std::to_string(msg->mission_id) + " is not the current one";
      RCLCPP_WARN(get_logger(), "%s", last_detail_.c_str());
      return;
    }
    if (msg->command == CMD_PAUSE && state_ == STATE_RUNNING) {
      stop_goal_locked();
      state_ = STATE_PAUSED;
      last_detail_.clear();
    } else if (msg->command == CMD_RESUME && state_ == STATE_PAUSED) {
      aborted_ = false;
      state_ = STATE_RUNNING;
      last_detail_.clear();
      start_next_locked();
    }
  }

  // mission_id 0 means "the current mission". After an arrival the next mission also counts.
  bool is_current_mission_locked(uint32_t mission_id) const
  {
    return mission_id == 0 || mission_id == active_mission_.mission_id ||
           (current_index_ < missions_.size() && mission_id == missions_[current_index_].mission_id);
  }

  // ---- One goal at a time ----

  // Starts missions_[current_index_], once the arrival signal is over and the previous goal has ended.
  void start_next_locked()
  {
    retry_at_.reset();
    if (arrival_active_) {
      return;  // the arrival timer calls this again
    }
    if (goal_live_) {
      stop_goal_locked();
      start_when_ended_ = true;
      return;
    }
    start_when_ended_ = false;
    ++attempt_;
    last_detail_.clear();

    if (missions_.empty() || current_index_ >= missions_.size()) {
      state_ = missions_.empty() ? STATE_IDLE : STATE_COMPLETED;
      active_mission_ = MissionSpec{};
      return;
    }
    show_next_mission_locked();
    if (active_mission_.mission_type != MISSION_GNSS_ONLY && active_mission_.mission_type != MISSION_COVER_VISION) {
      fail_locked("Unknown mission type");
      return;
    }
    request_map_crop_locked();
  }

  void show_next_mission_locked()
  {
    active_mission_ = current_index_ < missions_.size() ? missions_[current_index_] : MissionSpec{};
    current_waypoint_index_ = 0;
    total_waypoints_ = 0;
    distance_remaining_ = -1.0f;
  }

  // Ends whatever is under way. A goal stays "live" until its server reports how it ended.
  void stop_goal_locked()
  {
    start_when_ended_ = false;
    retry_at_.reset();
    if (!goal_live_) {
      ++attempt_;  // drops a map crop still in progress
      crop_deadline_.reset();
      return;
    }
    if (!cancel_deadline_) {
      cancel_deadline_ = Clock::now() + kGoalEndTimeout;
      if (cancel_goal_) {
        cancel_goal_();
      }
    }
  }

  void fail_locked(const std::string & reason)
  {
    state_ = STATE_FAILED;
    last_detail_ = reason;
    RCLCPP_ERROR(get_logger(), "Mission %u failed: %s", active_mission_.mission_id, reason.c_str());
  }

  void send_goal_locked()
  {
    const auto & spec = active_mission_;
    if (spec.mission_type == MISSION_GNSS_ONLY) {
      GnssOnly::Goal goal;
      goal.target_latitude = spec.target_latitude;
      goal.target_longitude = spec.target_longitude;
      send_goal_locked<GnssOnly>(
        gnss_client_, goal, "GnssOnly", {},
        [](const GnssOnly::Result & r) {return r.navigation_result;});
      return;
    }

    CoverVision::Goal goal;
    goal.target_latitude = spec.target_latitude;
    goal.target_longitude = spec.target_longitude;
    goal.target_radius = spec.target_radius;
    goal.detection_method = spec.detection_method;
    goal.object_type = spec.object_type;
    RCLCPP_INFO(
      get_logger(),
      "MissionMaster: CoverVision mission_id=%u detection_method=%u object_type=%d",
      spec.mission_id,
      static_cast<unsigned>(spec.detection_method),
      spec.object_type);
    send_goal_locked<CoverVision>(
      cover_client_, goal, "CoverVision",
      [this](const CoverVision::Feedback & fb) {
        total_waypoints_ = static_cast<uint32_t>(fb.total_waypoints);
        current_waypoint_index_ = static_cast<uint32_t>(fb.current_waypoint_index);
      },
      [](const CoverVision::Result & r) {return r.mission_result;});
  }

  // Callbacks carry the attempt they belong to, so an earlier goal cannot change the state of a later one.
  template<typename ActionT>
  void send_goal_locked(
    typename rclcpp_action::Client<ActionT>::SharedPtr client, const typename ActionT::Goal & goal,
    const std::string & name, std::function<void(const typename ActionT::Feedback &)> on_feedback,
    std::function<int32_t(const typename ActionT::Result &)> result_code)
  {
    using Handle = rclcpp_action::ClientGoalHandle<ActionT>;
    if (!client->wait_for_action_server(std::chrono::seconds(2))) {
      fail_locked(name + " action server unavailable");
      return;
    }

    const auto attempt = attempt_;
    typename rclcpp_action::Client<ActionT>::SendGoalOptions opts;
    opts.goal_response_callback =
      [this, attempt, client, name](typename Handle::SharedPtr handle) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (attempt != attempt_) {
          if (handle) {
            client->async_cancel_goal(handle);
          }
          return;
        }
        if (!handle) {
          on_goal_ended_locked(false, false, name + " goal rejected");
          return;
        }
        cancel_goal_ = [client, handle]() {
            try {
              client->async_cancel_goal(handle);
            } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
              // Already ended; its result is on the way.
            }
          };
        if (cancel_deadline_) {
          cancel_goal_();  // stopped before the goal was accepted
        }
      };
    opts.feedback_callback =
      [this, attempt, on_feedback](typename Handle::SharedPtr, const std::shared_ptr<const typename ActionT::Feedback> fb) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (attempt == attempt_ && on_feedback) {
          on_feedback(*fb);
        }
      };
    opts.result_callback =
      [this, attempt, name, result_code](const typename Handle::WrappedResult & result) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (attempt != attempt_) {
          return;
        }
        const int32_t code = result.result ? result_code(*result.result) : mr2_rover_auto::kResultFailed;
        on_goal_ended_locked(
          result.code == rclcpp_action::ResultCode::SUCCEEDED, code == mr2_rover_auto::kResultNavRejected,
          name + ": " + mr2_rover_auto::mission_result_text(code));
      };

    goal_live_ = true;
    cancel_deadline_.reset();
    cancel_goal_ = nullptr;
    server_ready_ = [client]() {return client->action_server_is_ready();};
    server_seen_ = Clock::now();
    client->async_send_goal(goal, opts);
  }

  void on_goal_ended_locked(bool succeeded, bool rejected, const std::string & reason)
  {
    const bool start = start_when_ended_;
    const bool stopped = cancel_deadline_.has_value();
    const bool replaced = list_replaced_;
    goal_live_ = false;
    start_when_ended_ = false;
    list_replaced_ = false;
    cancel_deadline_.reset();
    cancel_goal_ = nullptr;
    if (aborted_) {
      return;
    }

    if (succeeded && !replaced) {
      // Reached even if a Pause crossed it on the way.
      const bool via = is_via_point(active_mission_);
      ++current_index_;
      retries_ = 0;
      if (!via) {
        schedule_arrival_delay_locked();
      }
      if (state_ == STATE_RUNNING) {
        start_next_locked();
      }
      return;
    }
    if (stopped) {
      if (start && state_ == STATE_RUNNING) {
        start_next_locked();
      }
      return;
    }
    if (rejected && retries_ < nav_reject_retries_) {
      ++retries_;
      retry_at_ = Clock::now() + std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(nav_reject_retry_delay_sec_));
      last_detail_ = reason + ", retry " + std::to_string(retries_) + " of " + std::to_string(nav_reject_retries_);
      return;
    }
    fail_locked(reason);
  }

  // Deadlines are checked here so that no callback has to block while it waits.
  void on_timer()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto now = Clock::now();
      if (crop_deadline_ && now > *crop_deadline_) {
        crop_deadline_.reset();
        ++attempt_;
        fail_locked("map_cropper request timed out");
      }
      if (goal_live_ && server_ready_()) {
        server_seen_ = now;
      }
      if (goal_live_ && now - server_seen_ > kServerLostTimeout) {
        ++attempt_;
        on_goal_ended_locked(false, false, "Mission server stopped responding");
      }
      if (cancel_deadline_ && now > *cancel_deadline_) {
        ++attempt_;  // its result, if it ever comes, no longer matters
        on_goal_ended_locked(false, false, "Mission server did not confirm the cancel");
      }
      if (retry_at_ && now > *retry_at_ && state_ == STATE_RUNNING) {
        start_next_locked();
      }
    }
    publish_status();
  }

  void clear_costmaps_locked()
  {
    auto req = std::make_shared<nav2_msgs::srv::ClearEntireCostmap::Request>();
    if (clear_global_client_->service_is_ready()) {
      clear_global_client_->async_send_request(req);
    } else {
      RCLCPP_WARN(get_logger(), "Global costmap clear service not ready");
    }
    if (clear_local_client_->service_is_ready()) {
      clear_local_client_->async_send_request(req);
    } else {
      RCLCPP_WARN(get_logger(), "Local costmap clear service not ready");
    }
  }

  void request_map_crop_locked()
  {
    const auto & spec = active_mission_;
    if (!std::isfinite(spec.target_latitude) || !std::isfinite(spec.target_longitude)) {
      fail_locked("Map crop skipped: invalid target lat/lon");
      return;
    }
    if (!map_cropper_client_->wait_for_service(std::chrono::duration<double>(map_cropper_wait_timeout_sec_))) {
      fail_locked("map_cropper service unavailable");
      return;
    }

    auto request = std::make_shared<mr2_rover_auto::srv::CropMap::Request>();
    request->goal_latitude = spec.target_latitude;
    request->goal_longitude = spec.target_longitude;
    crop_deadline_ = Clock::now() + std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(map_cropper_response_timeout_sec_));
    map_cropper_client_->async_send_request(
      request,
      [this, attempt = attempt_](rclcpp::Client<mr2_rover_auto::srv::CropMap>::SharedFuture future) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (attempt != attempt_) {
          return;  // paused, aborted or replaced meanwhile
        }
        crop_deadline_.reset();
        const auto response = future.get();
        if (!response->success) {
          fail_locked("map_cropper failed: " + response->message);
          return;
        }
        send_goal_locked();
      });
  }

  void publish_status()
  {
    MissionStatus status;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      status.stamp = this->now();
      status.active_mission = active_mission_;
      status.state = state_;
      status.arrival = arrival_active_;
      status.current_waypoint_index = current_waypoint_index_;
      status.total_waypoints = total_waypoints_;
      status.distance_remaining = distance_remaining_;
      status.detail = last_detail_;
    }
    status_pub_->publish(status);
  }

  std::mutex mutex_;

  std::vector<MissionSpec> missions_;
  size_t current_index_{0};

  MissionSpec active_mission_{};
  uint8_t state_{STATE_IDLE};
  bool aborted_{false};           // set by Abort, cleared by Resume: a new list waits until then
  bool arrival_active_{false};

  uint32_t current_waypoint_index_{0};
  uint32_t total_waypoints_{0};
  float distance_remaining_{-1.0f};
  std::string last_detail_;
  rclcpp::Time arrival_until_{0, 0, RCL_ROS_TIME};
  rclcpp::TimerBase::SharedPtr arrival_timer_;
  double arrival_delay_sec_{10.0};

  uint64_t attempt_{0};           // identifies the current goal
  bool goal_live_{false};         // sent, and its server has not reported the end yet
  bool start_when_ended_{false};  // start the current mission once the live goal has ended
  bool list_replaced_{false};     // the live goal belongs to a list that was replaced
  std::function<void()> cancel_goal_;                  // set once the live goal is accepted
  std::optional<Clock::time_point> cancel_deadline_;   // set once the live goal is being cancelled
  std::function<bool()> server_ready_;                 // whether the live goal's server still exists
  Clock::time_point server_seen_;
  std::optional<Clock::time_point> crop_deadline_;
  std::optional<Clock::time_point> retry_at_;
  int retries_{0};
  int nav_reject_retries_{3};
  double nav_reject_retry_delay_sec_{2.0};

  rclcpp_action::Client<GnssOnly>::SharedPtr gnss_client_;
  rclcpp_action::Client<CoverVision>::SharedPtr cover_client_;
  rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr clear_global_client_;
  rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr clear_local_client_;
  rclcpp::CallbackGroup::SharedPtr map_cropper_group_;
  rclcpp::Client<mr2_rover_auto::srv::CropMap>::SharedPtr map_cropper_client_;

  rclcpp::Subscription<MissionList>::SharedPtr mission_list_sub_;
  rclcpp::Subscription<MissionControl>::SharedPtr mission_control_sub_;
  rclcpp::Publisher<MissionStatus>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr status_timer_;

  std::string mission_list_topic_;
  std::string mission_control_topic_;
  std::string status_topic_;
  std::string gnss_action_name_;
  std::string cover_action_name_;
  std::string clear_global_costmap_service_;
  std::string clear_local_costmap_service_;
  std::string map_cropper_service_;
  double map_cropper_wait_timeout_sec_{2.0};
  double map_cropper_response_timeout_sec_{15.0};

  void cancel_arrival_delay_locked()
  {
    arrival_active_ = false;
    arrival_until_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    if (arrival_timer_) {
      arrival_timer_->cancel();
      arrival_timer_.reset();
    }
  }

  void schedule_arrival_delay_locked()
  {
    if (arrival_delay_sec_ <= 0.0) {
      return;
    }

    arrival_active_ = true;
    arrival_until_ = this->now() + rclcpp::Duration::from_seconds(arrival_delay_sec_);

    if (arrival_timer_) {
      arrival_timer_->cancel();
      arrival_timer_.reset();
    }

    const auto delay = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(arrival_delay_sec_));
    arrival_timer_ = this->create_wall_timer(
      delay,
      [this]()
      {
        std::lock_guard<std::mutex> lock(mutex_);
        arrival_active_ = false;
        arrival_until_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
        if (arrival_timer_) {
          arrival_timer_->cancel();
          arrival_timer_.reset();
        }
        if (state_ == STATE_RUNNING) {
          start_next_locked();
        }
      });
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MissionMaster>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
