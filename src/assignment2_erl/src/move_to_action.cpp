#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <string>
#include <utility>

#include "yaml-cpp/yaml.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "plansys2_executor/ActionExecutorClient.hpp"

using namespace std::chrono_literals;

class MoveToAction : public plansys2::ActionExecutorClient
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  MoveToAction()
  : plansys2::ActionExecutorClient("move_to_action", 250ms)
  {
    locations_file_ = declare_parameter<std::string>("locations_file", "");
    load_locations();
    nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
  }

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State & previous_state) override
  {
    goal_sent_ = false;
    goal_handle_.reset();
    started_at_ = std::chrono::steady_clock::now();

    // PDDL signature: (move_to ?r ?from ?to) -> args[0]=robot, args[1]=from, args[2]=to
    const auto & args = get_arguments();
    if (args.size() < 3) {
      RCLCPP_ERROR(get_logger(), "move_to expected 3 arguments, got %zu", args.size());
      finish(false, 0.0, "Invalid arguments");
      return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
    }

    target_location_ = args[2];
    if (!locations_loaded_) {
      finish(false, 0.0, "Waypoint file could not be loaded");
      return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
    }
    if (locations_.find(target_location_) == locations_.end()) {
      RCLCPP_ERROR(get_logger(), "Unknown target location: '%s'", target_location_.c_str());
      finish(false, 0.0, "Unknown location");
      return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
    }

    RCLCPP_INFO(
      get_logger(), "Activating move_to: %s -> %s (%.1f, %.1f)",
      args[1].c_str(), target_location_.c_str(),
      locations_[target_location_].first, locations_[target_location_].second);

    return ActionExecutorClient::on_activate(previous_state);
  }

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State & previous_state) override
  {
    if (goal_handle_) {
      nav_client_->async_cancel_goal(goal_handle_);
      goal_handle_.reset();
    }
    return ActionExecutorClient::on_deactivate(previous_state);
  }

private:
  void load_locations()
  {
    if (locations_file_.empty()) {
      RCLCPP_ERROR(get_logger(), "The locations_file parameter is required");
      return;
    }

    try {
      const auto root = YAML::LoadFile(locations_file_);
      for (const auto & entry : root) {
        const auto name = entry.first.as<std::string>();
        const auto x = entry.second["x"].as<double>();
        const auto y = entry.second["y"].as<double>();
        if (!std::isfinite(x) || !std::isfinite(y)) {
          RCLCPP_ERROR(get_logger(), "Waypoint '%s' has non-finite coordinates", name.c_str());
          locations_.clear();
          return;
        }
        locations_[name] = {x, y};
      }

      if (locations_.empty()) {
        RCLCPP_ERROR(get_logger(), "No waypoints found in '%s'", locations_file_.c_str());
        return;
      }
      locations_loaded_ = true;
      RCLCPP_INFO(
        get_logger(), "Loaded %zu waypoints from '%s'",
        locations_.size(), locations_file_.c_str());
    } catch (const YAML::Exception & error) {
      RCLCPP_ERROR(
        get_logger(), "Could not load waypoints from '%s': %s",
        locations_file_.c_str(), error.what());
    }
  }

  void do_work() override
  {
    if (!goal_sent_) {
      // Non-blocking check so the lifecycle executor never freezes while waiting for Nav2
      if (!nav_client_->wait_for_action_server(0s)) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Waiting for Nav2 /navigate_to_pose action server...");
        return;
      }

      const auto & coords = locations_[target_location_];
      const double yaw = std::atan2(coords.second, coords.first);

      NavigateToPose::Goal goal_msg;
      goal_msg.pose.header.frame_id = "map";
      goal_msg.pose.header.stamp = now();
      goal_msg.pose.pose.position.x = coords.first;
      goal_msg.pose.pose.position.y = coords.second;
      goal_msg.pose.pose.orientation.z = std::sin(yaw * 0.5);
      goal_msg.pose.pose.orientation.w = std::cos(yaw * 0.5);

      auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();

      send_goal_options.goal_response_callback =
        [this](const GoalHandleNav::SharedPtr & handle) {
          if (!handle) {
            RCLCPP_ERROR(get_logger(), "Nav2 rejected goal to '%s'", target_location_.c_str());
            finish(false, 0.0, "Goal rejected by Nav2");
          } else {
            goal_handle_ = handle;
          }
        };

      send_goal_options.result_callback =
        [this](const GoalHandleNav::WrappedResult & result) {
          goal_handle_.reset();
          if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
            RCLCPP_INFO(get_logger(), "Reached location '%s'", target_location_.c_str());
            finish(true, 1.0, "Arrived at " + target_location_);
          } else {
            RCLCPP_ERROR(get_logger(), "Failed to reach '%s'", target_location_.c_str());
            finish(false, 0.0, "Navigation failed");
          }
        };

      nav_client_->async_send_goal(goal_msg, send_goal_options);
      goal_sent_ = true;
      return;
    }

    const double duration = get_planned_duration();
    const double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - started_at_).count();
    send_feedback(
      duration > 0.0 ? std::min(elapsed / duration, 0.95) : 0.5,
      "Navigating to " + target_location_);
  }

  std::map<std::string, std::pair<double, double>> locations_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  GoalHandleNav::SharedPtr goal_handle_;
  std::chrono::steady_clock::time_point started_at_;
  std::string target_location_;
  std::string locations_file_;
  bool locations_loaded_{false};
  bool goal_sent_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MoveToAction>();

  // Bind this executor to the PDDL action name "move_to" and configure its lifecycle
  node->set_parameter(rclcpp::Parameter("action_name", "move_to"));
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);

  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}