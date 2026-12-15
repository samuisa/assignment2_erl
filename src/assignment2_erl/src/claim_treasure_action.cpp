#include <chrono>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include "plansys2_executor/ActionExecutorClient.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

// Simulates claiming the treasure; PlanSys2 applies the PDDL effects on success.
class ClaimTreasureAction : public plansys2::ActionExecutorClient
{
public:
  ClaimTreasureAction()
  : plansys2::ActionExecutorClient("claim_treasure_action", 250ms)
  {
    cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
  }

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State & previous_state) override
  {
    cmd_vel_pub_->on_activate();
    geometry_msgs::msg::Twist stop_msg;  // tutti i campi (linear e angular) sono inizializzati a 0.0
    cmd_vel_pub_->publish(stop_msg);

    active_ = false;
    started_at_ = std::chrono::steady_clock::now();

    const auto & args = get_arguments();
    if (args.size() < 2) {
      RCLCPP_ERROR(get_logger(), "claim_treasure expects robot and location arguments");
      finish(false, 0.0, "Invalid claim_treasure arguments");
      return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
    }

    // PDDL arguments are ordered as robot, then location.
    robot_ = args[0];
    location_ = args[1];
    const auto result = ActionExecutorClient::on_activate(previous_state);
    active_ =
      result == rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
    return result;
  }

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State & previous_state) override
  {
    active_ = false;
    cmd_vel_pub_->on_deactivate();
    return ActionExecutorClient::on_deactivate(previous_state);
  }

private:
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  std::string robot_;
  std::string location_;
  std::chrono::steady_clock::time_point started_at_;
  bool active_{false};

  void do_work() override
  {
    if (!active_) {
      return;
    }

    const double duration = get_planned_duration();
    const double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - started_at_).count();

    // Keep the simulated action duration aligned with the planner's duration.
    if (elapsed >= duration) {
      RCLCPP_INFO(
        get_logger(), "Treasure claimed by %s at %s",
        robot_.c_str(), location_.c_str());
      active_ = false;
      finish(true, 1.0, "Treasure claimed");
      return;
    }

    send_feedback(
      duration > 0.0 ? elapsed / duration : 0.0,
      "Claiming treasure (simulated)");
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ClaimTreasureAction>();
  // Register this executor for the PDDL action named "claim_treasure".
  node->set_parameter(rclcpp::Parameter("action_name", "claim_treasure"));
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}