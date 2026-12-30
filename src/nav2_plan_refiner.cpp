#include "mbf_nav2_connector/nav2_plan_refiner.hpp"
#include "mbf_nav2_connector/error_mapping.hpp"
#include <mbf_msgs/action/refine_path.hpp>
#include <mbf_utility/navigation_utility.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <chrono>

using namespace std::chrono_literals;

namespace mbf_nav2_connector
{

static double pathLength(const std::vector<geometry_msgs::msg::PoseStamped>& path)
{
  double length = 0.0;
  for (size_t i = 1; i < path.size(); ++i) {
    length += mbf_utility::distance(path[i - 1], path[i]);
  }
  return length;
}

void Nav2PlanRefiner::initialize(const std::string name, const rclcpp::Node::SharedPtr& node_handle)
{
  name_ = name;
  node_ = node_handle;
  
  nav2_smoother_action_ = node_->declare_parameter(name_ + ".nav2_smoother_action", nav2_smoother_action_);
  nav2_smoother_name_ = node_->declare_parameter(name_ + ".nav2_smoother_name", nav2_smoother_name_);
  max_smoothing_duration_ = node_->declare_parameter(name_ + ".max_smoothing_duration", max_smoothing_duration_);
  check_for_collisions_ = node_->declare_parameter(name_ + ".check_for_collisions", check_for_collisions_);
  action_timeout_ = node_->declare_parameter(name_ + ".action_timeout", action_timeout_);
  
  action_client_ = rclcpp_action::create_client<SmoothPath>(node_, nav2_smoother_action_);
  
  RCLCPP_INFO(node_->get_logger(), 
    "Nav2PlanRefiner plugin '%s' initialized. Connecting to action server '%s' with smoother '%s'",
    name_.c_str(), nav2_smoother_action_.c_str(), nav2_smoother_name_.c_str());
}

uint32_t Nav2PlanRefiner::applyRefinement(
  const std::vector<geometry_msgs::msg::PoseStamped>& plan,
  std::vector<geometry_msgs::msg::PoseStamped>& refined_plan,
  float& position_error,
  float& orientation_error,
  float& path_length_ratio,
  std::string& message)
{
  using Result = mbf_msgs::action::RefinePath::Result;
  
  if (plan.empty()) {
    message = "Cannot refine an empty plan";
    return Result::FAILURE;
  }
  
  if (!action_client_->wait_for_action_server(5s)) {
    message = "Action server " + nav2_smoother_action_ + " not available";
    return Result::INTERNAL_ERROR;
  }
  
  auto goal_msg = SmoothPath::Goal();
  goal_msg.path.header = plan.front().header;
  goal_msg.path.poses = plan;
  goal_msg.smoother_id = nav2_smoother_name_;
  goal_msg.max_smoothing_duration = rclcpp::Duration::from_seconds(max_smoothing_duration_);
  goal_msg.check_for_collisions = check_for_collisions_;
  
  // Wait for goal to be accepted (don't spin - MBF already has an executor)
  auto goal_handle_future = action_client_->async_send_goal(goal_msg);
  if (goal_handle_future.wait_for(5s) != std::future_status::ready) {
    message = "Failed to send goal to action server - timeout";
    return Result::INTERNAL_ERROR;
  }
  const auto goal_handle = goal_handle_future.get();
  if (!goal_handle) {
    message = "Goal was rejected by server";
    return Result::FAILURE;
  }
  {
    std::lock_guard<std::mutex> lock(goal_mutex_);
    goal_handle_ = goal_handle;
  }
  
  auto result_future = action_client_->async_get_result(goal_handle);
  if (result_future.wait_for(std::chrono::duration<double>(action_timeout_)) != std::future_status::ready) {
    message = "Smoothing action timed out after " + std::to_string(action_timeout_) + " seconds";
    cancel();
    return Result::FAILURE;
  }
  
  const auto result = result_future.get();
  if (result.code == rclcpp_action::ResultCode::CANCELED) {
    message = "Smoothing was canceled";
    return Result::CANCELED;
  }
  if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
    message = PlanRefinerErrorMapping::message(*result.result);
    return PlanRefinerErrorMapping::outcome(*result.result);
  }
  
  refined_plan = result.result->path.poses;
  if (refined_plan.empty()) {
    message = "Nav2 returned an empty path";
    return Result::FAILURE;
  }
  
  const double plan_length = pathLength(plan);
  position_error = mbf_utility::distance(plan.back(), refined_plan.back());
  orientation_error = mbf_utility::angle(plan.back(), refined_plan.back());
  path_length_ratio = plan_length > 0.0 ? pathLength(refined_plan) / plan_length : 1.0;
  
  message = result.result->was_completed ?
    "Smoothing succeeded" : "Smoothing stopped at the time limit, the path is only partly smoothed";
  return Result::SUCCESS;
}

bool Nav2PlanRefiner::cancel()
{
  std::lock_guard<std::mutex> lock(goal_mutex_);
  if (goal_handle_) {
    try {
      // Do not wait for the response: MBF calls this from the executor thread that has to process it.
      // applyRefinement returns once Nav2 has canceled the goal.
      action_client_->async_cancel_goal(goal_handle_);
    } catch (const rclcpp_action::exceptions::UnknownGoalHandleError&) {
      // goal already finished
    }
  }
  return true;
}

}  // namespace mbf_nav2_connector

// Register this refiner as a mbf_simple_core::SimplePlanRefiner plugin
PLUGINLIB_EXPORT_CLASS(mbf_nav2_connector::Nav2PlanRefiner, mbf_simple_core::SimplePlanRefiner)
