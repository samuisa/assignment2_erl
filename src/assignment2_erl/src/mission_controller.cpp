#include <algorithm>
#include <chrono>
#include <cctype>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "plansys2_domain_expert/DomainExpertClient.hpp"
#include "plansys2_problem_expert/ProblemExpertClient.hpp"
#include "plansys2_planner/PlannerClient.hpp"
#include "plansys2_executor/ExecutorClient.hpp"
#include "plansys2_msgs/msg/action_execution_info.hpp"
#include "plansys2_msgs/msg/plan.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"

using namespace std::chrono_literals;

class MissionController : public rclcpp::Node
{
public:
  MissionController()
  : Node("mission_controller")
  {
    first_waypoint_ = declare_parameter<std::string>("first_waypoint", "a");
    std::transform(
      first_waypoint_.begin(), first_waypoint_.end(), first_waypoint_.begin(),
      [](unsigned char ch) {return static_cast<char>(std::tolower(ch));});
  }

  /**
   * @brief Populates the initial PDDL objects and starting facts in PlanSys2's
   *        live knowledge base (Problem Expert).
   */
  bool init_knowledge_base()
  {
    // Clients must use this node, which is shared-owned before this method is called.
    domain_expert_ = std::make_shared<plansys2::DomainExpertClient>(shared_from_this());
    problem_expert_ = std::make_shared<plansys2::ProblemExpertClient>(shared_from_this());
    planner_client_ = std::make_shared<plansys2::PlannerClient>(shared_from_this());
    executor_client_ = std::make_shared<plansys2::ExecutorClient>(shared_from_this());

    // Wait until PlanSys2 lifecycle nodes are active and serving the domain
    while (rclcpp::ok() && domain_expert_->getDomain().empty()) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Waiting for PlanSys2 domain_expert and problem_expert to become active...");
      rclcpp::sleep_for(500ms);
    }

    if (!rclcpp::ok()) {
      return false;
    }

    RCLCPP_INFO(get_logger(), "Initializing PlanSys2 Problem Expert knowledge base...");

    const std::set<std::string> valid_waypoints{"a", "b", "c", "d"};
    if (valid_waypoints.count(first_waypoint_) == 0) {
      RCLCPP_ERROR(
        get_logger(), "Invalid first_waypoint '%s'; expected a, b, c or d",
        first_waypoint_.c_str());
      return false;
    }

    // The PDDL problem provides the objects and robot state; replace any
    // default target so the selected waypoint is the only initial clue.
    for (const auto & predicate : problem_expert_->getPredicates()) {
      if (predicate.name == "target" && !problem_expert_->removePredicate(predicate)) {
        RCLCPP_ERROR(get_logger(), "Could not remove the PDDL problem's initial target");
        return false;
      }
    }

    const auto target = plansys2::Predicate("(target " + first_waypoint_ + ")");
    if (!problem_expert_->addPredicate(target)) {
      RCLCPP_ERROR(
        get_logger(), "Could not set first target to '%s'", first_waypoint_.c_str());
      return false;
    }

    RCLCPP_INFO(
      get_logger(), "Initial knowledge set; first waypoint is '%s'",
      first_waypoint_.c_str());

    // Wait until Nav2 (bt_navigator) reaches ACTIVE state before launching plans
    auto bt_state_client =
      create_client<lifecycle_msgs::srv::GetState>("/bt_navigator/get_state");

    while (rclcpp::ok()) {
      if (bt_state_client->wait_for_service(500ms)) {
        auto req = std::make_shared<lifecycle_msgs::srv::GetState::Request>();
        auto future = bt_state_client->async_send_request(req);
        if (rclcpp::spin_until_future_complete(shared_from_this(), future, 1s) ==
          rclcpp::FutureReturnCode::SUCCESS &&
          future.get()->current_state.id == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
        {
          break;
        }
      }
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Waiting for Nav2 (/bt_navigator) to become ACTIVE...");
      rclcpp::sleep_for(500ms);
    }

    if (!rclcpp::ok()) {
      return false;
    }

    return true;
  }

  /**
   * @brief Main mission loop:
   *        1. Try to plan directly for the final goal (treasure_found).
   *        2. If not solvable yet, build an exploration goal to read all known
   *           unread clues: (and (clue_read l1) (clue_read l2) ...).
   *        3. Execute the plan (read_clue updates the knowledge base) and repeat.
   */
  void run_mission()
  {
    while (rclcpp::ok()) {
      const std::string domain = domain_expert_->getDomain();

      // --- STEP 1: Check if the real mission goal (treasure_found) can be planned ---
      problem_expert_->setGoal(plansys2::Goal("(and (treasure_found))"));
      auto final_plan = planner_client_->getPlan(domain, problem_expert_->getProblem());

      if (final_plan.has_value()) {
        RCLCPP_INFO(get_logger(), "Full plan to (treasure_found) found! Executing final sequence...");
        log_plan(final_plan.value());

        if (execute_plan(final_plan.value())) {
          RCLCPP_INFO(get_logger(), "*** TREASURE FOUND! Mission accomplished. ***");
          return;
        }
        RCLCPP_WARN(get_logger(), "Execution of final treasure plan failed; retrying...");
        rclcpp::sleep_for(1s);
        continue;
      }

      // --- STEP 2: Final goal not reachable yet -> explore unread known targets ---
      RCLCPP_INFO(get_logger(), "No plan for (treasure_found) yet. Checking unread clue locations...");

      std::vector<std::string> unread_targets = get_unread_targets();
      if (unread_targets.empty()) {
        // Fallback: if the starting waypoint was a dead end with no further clues,
        // enable exploration of the remaining waypoints.
        RCLCPP_WARN(
          get_logger(),
          "No unread targets revealed; enabling fallback exploration of all waypoints.");
        for (const auto & location : {"a", "b", "c", "d"}) {
          const auto target = plansys2::Predicate("(target " + std::string(location) + ")");
          if (!problem_expert_->existPredicate(target) &&
            !problem_expert_->addPredicate(target))
          {
            RCLCPP_ERROR(
              get_logger(), "Could not enable exploration of waypoint '%s'", location);
            return;
          }
        }

        unread_targets = get_unread_targets();
        if (unread_targets.empty()) {
          RCLCPP_ERROR(
            get_logger(),
            "No unread targets left and (treasure_found) is still unreachable. Mission failed!");
          return;
        }
      }

      // Build conjunctive PDDL goal: (and (clue_read l1) (clue_read l2) ...)
      std::string explore_goal = "(and";
      for (const auto & loc : unread_targets) {
        explore_goal += " (clue_read " + loc + ")";
      }
      explore_goal += ")";

      RCLCPP_INFO(get_logger(), "Setting exploration goal: %s", explore_goal.c_str());
      problem_expert_->setGoal(plansys2::Goal(explore_goal));

      auto explore_plan = planner_client_->getPlan(domain, problem_expert_->getProblem());
      if (!explore_plan.has_value()) {
        RCLCPP_ERROR(
          get_logger(), "Planner could not find a plan for exploration goal: %s",
          explore_goal.c_str());
        return;
      }

      log_plan(explore_plan.value());

      // --- STEP 3: Execute exploration plan (read_clue will inject new facts) ---
      if (!execute_plan(explore_plan.value())) {
        RCLCPP_ERROR(get_logger(), "Exploration plan execution failed. Aborting mission.");
        return;
      }
    }
  }

private:
  /**
   * @brief Queries the Problem Expert for all (target ?l) predicates that do not
   *        yet have a matching (clue_read ?l) predicate.
   */
  std::vector<std::string> get_unread_targets()
  {
    std::set<std::string> targets;
    std::set<std::string> read_clues;

    const auto predicates = problem_expert_->getPredicates();
    for (const auto & pred : predicates) {
      if (pred.parameters.empty()) {
        continue;
      }
      const std::string & loc = pred.parameters[0].name;

      if (pred.name == "target") {
        targets.insert(loc);
      } else if (pred.name == "clue_read") {
        read_clues.insert(loc);
      }
    }

    std::vector<std::string> unread;
    for (const auto & t : targets) {
      if (read_clues.find(t) == read_clues.end()) {
        unread.push_back(t);
      }
    }
    return unread;
  }

  /**
   * @brief Sends a computed plan to PlanSys2's ExecutorClient and blocks until
   *        all actions finish or an action fails.
   */
  bool execute_plan(const plansys2_msgs::msg::Plan & plan)
  {
    if (!executor_client_->start_plan_execution(plan)) {
      RCLCPP_ERROR(get_logger(), "ExecutorClient refused to start plan execution.");
      return false;
    }

    rclcpp::Rate rate(5);  // Monitor execution at 5 Hz
    while (rclcpp::ok() && executor_client_->execute_and_check_plan()) {
      auto feedback = executor_client_->getFeedBack();
      for (const auto & status : feedback.action_execution_status) {
        if (status.status == plansys2_msgs::msg::ActionExecutionInfo::EXECUTING) {
          RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Running: %s (%.0f%%) | %s",
            status.action_full_name.c_str(),
            status.completion * 100.0,
            status.message_status.c_str());
        }
      }

      rclcpp::spin_some(shared_from_this());
      rate.sleep();
    }

    const auto result = executor_client_->getResult();
    return result.has_value() &&
      result.value().result == plansys2::ExecutorClient::ExecutePlan::Result::SUCCESS;
  }

  /**
   * @brief Prints the sequence of durative actions generated by KAIROS.
   */
  void log_plan(const plansys2_msgs::msg::Plan & plan)
  {
    RCLCPP_INFO(get_logger(), "--- Generated Plan (%zu actions) ---", plan.items.size());
    for (const auto & item : plan.items) {
      RCLCPP_INFO(
        get_logger(), "  [%.2fs] %s (duration: %.2fs)",
        item.time, item.action.c_str(), item.duration);
    }
  }

  std::shared_ptr<plansys2::DomainExpertClient>  domain_expert_;
  std::shared_ptr<plansys2::ProblemExpertClient> problem_expert_;
  std::shared_ptr<plansys2::PlannerClient>       planner_client_;
  std::shared_ptr<plansys2::ExecutorClient>      executor_client_;
  std::string first_waypoint_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto controller = std::make_shared<MissionController>();

  if (controller->init_knowledge_base()) {
    controller->run_mission();
  }

  rclcpp::shutdown();
  return 0;
}