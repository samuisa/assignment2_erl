#include <algorithm>
#include <chrono>
#include <cctype>
#include <exception>
#include <memory>
#include <string>

#include "assignment_msg/msg/aruco_info.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include "plansys2_executor/ActionExecutorClient.hpp"
#include "plansys2_problem_expert/ProblemExpertClient.hpp"
#include "rclcpp/rclcpp.hpp"
#include "treasure_hunt_interfaces/srv/get_clue.hpp"

using namespace std::chrono_literals;

class ReadClueAction : public plansys2::ActionExecutorClient
{
public:
  using GetClue = treasure_hunt_interfaces::srv::GetClue;

  ReadClueAction()
  : plansys2::ActionExecutorClient("read_clue_action", 250ms)
  {
    service_timeout_sec_ = declare_parameter<double>("service_timeout_sec", 10.0);
    recent_detection_max_age_sec_ =
      declare_parameter<double>("recent_detection_max_age_sec", 5.0);

    aruco_info_sub_ = create_subscription<assignment_msg::msg::ArucoInfo>(
      "/aruco_info", 10,
      [this](const assignment_msg::msg::ArucoInfo::ConstSharedPtr msg) {
        if (msg->marker_id <= 0) {
          return;
        }
        latest_marker_id_ = msg->marker_id;
        latest_marker_time_ = std::chrono::steady_clock::now();

        if (action_active_ && !request_sent_) {
          marker_id_ = msg->marker_id;
          aruco_info_received_ = true;
        }
      });
    clue_client_ = create_client<GetClue>("/get_clue");
  }

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State & previous_state) override
  {
    aruco_info_received_ = request_sent_ = action_active_ = completed_ = false;
    marker_id_ = 0;
    started_at_ = std::chrono::steady_clock::now();

    const auto & args = get_arguments();
    if (args.size() < 2) {
      finish(false, 0.0, "Invalid read_clue arguments");
      return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
    }

    target_location_ = normalize(args[1]);
    problem_expert_ = std::make_shared<plansys2::ProblemExpertClient>(shared_from_this());

    // Reuse a valid detection captured right before read_clue activated (e.g. by search_marker)
    if (latest_marker_id_ > 0) {
      const double age = std::chrono::duration<double>(
        started_at_ - latest_marker_time_).count();
      if (age <= recent_detection_max_age_sec_) {
        marker_id_ = latest_marker_id_;
        aruco_info_received_ = true;
        RCLCPP_INFO(
          get_logger(), "Using recent detection of marker %d at '%s' (%.2fs ago)",
          marker_id_, target_location_.c_str(), age);
      }
    }

    const auto result = ActionExecutorClient::on_activate(previous_state);
    action_active_ =
      result == rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
    return result;
  }

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State & previous_state) override
  {
    action_active_ = aruco_info_received_ = false;
    latest_marker_id_ = 0;
    return ActionExecutorClient::on_deactivate(previous_state);
  }

private:
  rclcpp::Subscription<assignment_msg::msg::ArucoInfo>::SharedPtr aruco_info_sub_;
  rclcpp::Client<GetClue>::SharedPtr clue_client_;
  std::shared_ptr<plansys2::ProblemExpertClient> problem_expert_;
  std::string target_location_;
  std::chrono::steady_clock::time_point started_at_;
  std::chrono::steady_clock::time_point latest_marker_time_;
  int32_t marker_id_{0};
  int32_t latest_marker_id_{0};
  double service_timeout_sec_{10.0};
  double recent_detection_max_age_sec_{5.0};
  bool aruco_info_received_{false};
  bool request_sent_{false};
  bool action_active_{false};
  bool completed_{false};

  static std::string normalize(std::string location)
  {
    std::transform(
      location.begin(), location.end(), location.begin(),
      [](unsigned char ch) {return static_cast<char>(std::tolower(ch));});
    return location;
  }

  void do_work() override
  {
    if (!action_active_ || completed_) {
      return;
    }
    if (std::chrono::duration<double>(
        std::chrono::steady_clock::now() - started_at_).count() > service_timeout_sec_)
    {
      complete(false, "Timed out waiting for marker or /get_clue");
      return;
    }
    if (request_sent_) {
      send_feedback(0.7, "Waiting for clue response");
      return;
    }
    if (!aruco_info_received_) {
      send_feedback(0.2, "Waiting for target marker detection");
      return;
    }
    if (!clue_client_->service_is_ready()) {
      send_feedback(0.3, "Waiting for /get_clue service");
      return;
    }

    auto request = std::make_shared<GetClue::Request>();
    request->marker_id = marker_id_;
    request_sent_ = true;
    clue_client_->async_send_request(
      request, [this, id = marker_id_](rclcpp::Client<GetClue>::SharedFuture future) {
        handle_response(id, future);
      });
  }

  void handle_response(
    int32_t marker_id, rclcpp::Client<GetClue>::SharedFuture future)
  {
    if (!action_active_ || completed_) {
      return;
    }

    try {
      const auto response = future.get();
      if (!response->valid) {
        complete(false, "Oracle rejected detected marker");
      } else if (normalize(response->location) != target_location_) {
        complete(false, "Clue location does not match the PDDL action");
      } else if (!update_knowledge_base(*response)) {
        complete(false, "Failed to update PlanSys2 knowledge base");
      } else {
        RCLCPP_INFO(
          get_logger(), "Read marker %d at %s: %s", marker_id,
          response->location.c_str(), response->description.c_str());
        complete(true, "Read clue at " + target_location_);
      }
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_logger(), "Request for marker %d failed: %s", marker_id, error.what());
      complete(false, "Failed to get clue from oracle");
    }
  }

  bool add_predicate(const std::string & expression)
  {
    const plansys2::Predicate predicate(expression);
    if (problem_expert_->existPredicate(predicate)) {
      return true;
    }
    if (problem_expert_->addPredicate(predicate)) {
      return true;
    }
    RCLCPP_ERROR(get_logger(), "Could not add PDDL predicate: %s", expression.c_str());
    return false;
  }

  bool update_knowledge_base(const GetClue::Response & response)
  {
    const auto add_fact = [this](const std::string & name, const std::string & location) {
        return add_predicate("(target " + location + ")") &&
               add_predicate("(" + name + " " + location + ")");
      };

    for (const auto & location : response.clue_locations) {
      const auto target = normalize(location);
      if (!target.empty() && !add_predicate("(target " + target + ")")) {
        return false;
      }
    }

    return (!response.key_here || add_fact("key_at", target_location_)) &&
           (response.key_location.empty() ||
           add_fact("key_at", normalize(response.key_location))) &&
           (!response.treasure_here || add_fact("treasure_at", target_location_)) &&
           (response.treasure_location.empty() ||
           add_fact("treasure_at", normalize(response.treasure_location)));
  }

  void complete(bool success, const std::string & message)
  {
    if (!completed_) {
      completed_ = true;
      latest_marker_id_ = 0;
      finish(success, success ? 1.0 : 0.0, message);
    }
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ReadClueAction>();
  node->set_parameter(rclcpp::Parameter("action_name", "read_clue"));
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}