#include <algorithm>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include "assignment_msg/msg/aruco_info.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include "plansys2_executor/ActionExecutorClient.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

class SearchMarkerAction : public plansys2::ActionExecutorClient
{
public:
  SearchMarkerAction()
  : plansys2::ActionExecutorClient("search_marker_action", 100ms)
  {
    search_speed_ = declare_parameter<double>("search_angular_speed", 0.35);
    search_timeout_sec_ = declare_parameter<double>("search_timeout_sec", 25.0);
    recent_detection_age_sec_ = declare_parameter<double>("recent_detection_age_sec", 5.0);

    aruco_info_sub_ = create_subscription<assignment_msg::msg::ArucoInfo>(
      "/aruco_info", 10,
      [this](const assignment_msg::msg::ArucoInfo::ConstSharedPtr msg) {
        if (msg->marker_id <= 0) {
          return;
        }
        std::lock_guard<std::mutex> lock(state_mutex_);
        latest_marker_id_ = msg->marker_id;
        latest_marker_time_ = std::chrono::steady_clock::now();

        if (action_active_ && !completed_) {
          stop_robot();
        }
      });

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
  }

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State & previous_state) override
  {
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      completed_ = false;
      action_active_ = false;
      started_at_ = std::chrono::steady_clock::now();
    }

    const auto & args = get_arguments();
    if (args.size() < 2) {
      RCLCPP_ERROR(
        get_logger(), "search_marker expected robot and location arguments, got %zu",
        args.size());
      finish(false, 0.0, "Invalid search_marker arguments");
      return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
    }

    target_location_ = args[1];
    RCLCPP_INFO(
      get_logger(), "Checking / searching marker at location '%s'", target_location_.c_str());
    const auto result = ActionExecutorClient::on_activate(previous_state);

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      action_active_ =
        result == rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
    }
    return result;
  }

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State & previous_state) override
  {
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      action_active_ = false;
    }
    stop_robot();
    return ActionExecutorClient::on_deactivate(previous_state);
  }

private:
  rclcpp::Subscription<assignment_msg::msg::ArucoInfo>::SharedPtr aruco_info_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  std::mutex state_mutex_;
  std::chrono::steady_clock::time_point started_at_;
  std::chrono::steady_clock::time_point latest_marker_time_;
  std::string target_location_;
  int32_t latest_marker_id_{0};
  double search_speed_{0.35};
  double search_timeout_sec_{25.0};
  double recent_detection_age_sec_{5.0};
  bool action_active_{false};
  bool completed_{false};

  bool has_recent_marker_locked(const std::chrono::steady_clock::time_point & now) const
  {
    if (latest_marker_id_ <= 0) {
      return false;
    }
    const double age = std::chrono::duration<double>(now - latest_marker_time_).count();
    return age <= recent_detection_age_sec_;
  }

  void do_work() override
  {
    std::unique_lock<std::mutex> lock(state_mutex_);
    if (!action_active_ || completed_) {
      return;
    }

    const auto now = std::chrono::steady_clock::now();

    // 1) Se il marker è già in /aruco_info (rilevato all'arrivo o durante la rotazione), stop e fine
    if (has_recent_marker_locked(now)) {
      completed_ = true;
      const int32_t marker_id = latest_marker_id_;
      const std::string location = target_location_;
      latest_marker_id_ = 0;
      stop_robot();
      lock.unlock();
      RCLCPP_INFO(
        get_logger(), "Detected target marker %d at location '%s'",
        marker_id, location.c_str());
      finish(true, 1.0, "Target marker detected");
      return;
    }

    const double elapsed = std::chrono::duration<double>(now - started_at_).count();
    if (elapsed > search_timeout_sec_) {
      completed_ = true;
      stop_robot();
      lock.unlock();
      finish(false, 0.0, "Timed out searching for target marker");
      return;
    }

    // 2) Altrimenti ruota sul posto finché /aruco_info non rileva un marker
    geometry_msgs::msg::Twist command;
    command.angular.z = search_speed_;
    cmd_pub_->publish(command);
    send_feedback(
      std::min(elapsed / search_timeout_sec_, 0.9),
      "Searching for target marker");
  }

  void stop_robot()
  {
    cmd_pub_->publish(geometry_msgs::msg::Twist());
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<SearchMarkerAction>();
  node->set_parameter(rclcpp::Parameter("action_name", "search_marker"));
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}