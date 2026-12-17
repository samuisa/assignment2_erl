#include <algorithm>
#include <chrono>
#include <cmath>
#include <cctype>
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
  : plansys2::ActionExecutorClient("read_clue_action")
  {
    service_timeout_sec_ = declare_parameter<double>("service_timeout_sec", 10.0);
    recent_age_sec_ = declare_parameter<double>("recent_detection_max_age_sec", 3.0);

    aruco_sub_ = create_subscription<assignment_msg::msg::ArucoInfo>(
      "/aruco_info", 10,
      [this](const assignment_msg::msg::ArucoInfo::ConstSharedPtr msg) {
        if (msg->marker_id <= 0) {
          return;
        }
        last_marker_id_ = msg->marker_id;
        last_marker_time_ = std::chrono::steady_clock::now();
        if (marker_id_ == 0 && !request_sent_) {
          marker_id_ = msg->marker_id;
        }
      });

    clue_client_ = create_client<GetClue>("/get_clue");
  }

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State & previous_state) override
  {
    marker_id_ = 0;
    request_sent_ = false;
    started_at_ = std::chrono::steady_clock::now();

    const auto & args = get_arguments();
    if (args.size() < 2) {
      finish(false, 0.0, "Invalid read_clue arguments");
      return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
    }

    target_ = to_lower(args[1]);
    problem_expert_ = std::make_shared<plansys2::ProblemExpertClient>(shared_from_this());

    const double age = std::chrono::duration<double>(started_at_ - last_marker_time_).count();
    if (last_marker_id_ > 0 && age <= recent_age_sec_) {
      marker_id_ = last_marker_id_;
    }

    return ActionExecutorClient::on_activate(previous_state);
  }

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State & previous_state) override
  {
    last_marker_id_ = 0;
    return ActionExecutorClient::on_deactivate(previous_state);
  }

private:
  static std::string to_lower(std::string s)
  {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {return std::tolower(c);});
    return s;
  }

  void add_fact(const std::string & expr)
  {
    const plansys2::Predicate pred(expr);
    if (!problem_expert_->existPredicate(pred)) {
      problem_expert_->addPredicate(pred);
    }
  }

  void do_work() override
  {
    const double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - started_at_).count();

    if (elapsed > service_timeout_sec_) {
      finish(false, 0.0, "Timed out waiting for marker or /get_clue");
      return;
    }
    if (request_sent_ || marker_id_ == 0 || !clue_client_->service_is_ready()) {
      send_feedback(0.5, "Reading clue");
      return;
    }

    auto req = std::make_shared<GetClue::Request>();
    req->marker_id = marker_id_;
    request_sent_ = true;

    clue_client_->async_send_request(
      req, [this, id = marker_id_](rclcpp::Client<GetClue>::SharedFuture future) {
        const auto res = future.get();
        if (!res->valid || to_lower(res->location) != target_) {
          finish(false, 0.0, "Invalid clue or location mismatch");
          return;
        }

        for (const auto & loc : res->clue_locations) {
          if (!loc.empty()) {
            add_fact("(target " + to_lower(loc) + ")");
          }
        }
        if (res->key_here) {
          add_fact("(target " + target_ + ")");
          add_fact("(key_at " + target_ + ")");
        }
        if (!res->key_location.empty()) {
          const auto loc = to_lower(res->key_location);
          add_fact("(target " + loc + ")");
          add_fact("(key_at " + loc + ")");
        }
        if (res->treasure_here) {
          add_fact("(target " + target_ + ")");
          add_fact("(treasure_at " + target_ + ")");
        }
        if (!res->treasure_location.empty()) {
          const auto loc = to_lower(res->treasure_location);
          add_fact("(target " + loc + ")");
          add_fact("(treasure_at " + loc + ")");
        }
        last_marker_id_ = 0;
        finish(true, 1.0, "Read clue at " + target_);
      });
  }

  rclcpp::Subscription<assignment_msg::msg::ArucoInfo>::SharedPtr aruco_sub_;
  rclcpp::Client<GetClue>::SharedPtr clue_client_;
  std::shared_ptr<plansys2::ProblemExpertClient> problem_expert_;
  std::string target_;
  std::chrono::steady_clock::time_point started_at_;
  std::chrono::steady_clock::time_point last_marker_time_;
  int32_t marker_id_{0};
  int32_t last_marker_id_{0};
  double service_timeout_sec_{10.0};
  double recent_age_sec_{3.0};
  bool request_sent_{false};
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