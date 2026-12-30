#ifndef MBF_NAV2_CONNECTOR__NAV2_PLAN_REFINER_HPP_
#define MBF_NAV2_CONNECTOR__NAV2_PLAN_REFINER_HPP_

#include <mutex>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "mbf_simple_core/simple_plan_refiner.hpp"
#include "nav2_msgs/action/smooth_path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

namespace mbf_nav2_connector
{

/**
 * @brief Nav2 Plan Refiner Plugin that forwards MBF refiner calls to Nav2 SmoothPath action
 * 
 * This plugin implements the MBF SimplePlanRefiner interface and acts as a client
 * to Nav2's SmoothPath action server (smoother_server), effectively bridging MBF and Nav2.
 */
class Nav2PlanRefiner : public mbf_simple_core::SimplePlanRefiner
{
public:
  using SmoothPath = nav2_msgs::action::SmoothPath;
  using GoalHandleSmoothPath = rclcpp_action::ClientGoalHandle<SmoothPath>;

  /**
   * @brief Initialize the refiner plugin
   * @param name The name of the refiner
   * @param node_handle Shared pointer to the ROS 2 node
   */
  void initialize(const std::string name, const rclcpp::Node::SharedPtr& node_handle) override;

  /**
   * @brief Smooth a plan
   * @param plan The plan to smooth
   * @param refined_plan The smoothed plan
   * @param position_error Distance between the end points of both plans
   * @param orientation_error Angle between the end points of both plans
   * @param path_length_ratio Length of the smoothed plan divided by the length of the original plan
   * @param message An optional message about the result
   * @return The outcome code indicating success or failure
   */
  uint32_t applyRefinement(
    const std::vector<geometry_msgs::msg::PoseStamped>& plan,
    std::vector<geometry_msgs::msg::PoseStamped>& refined_plan,
    float& position_error,
    float& orientation_error,
    float& path_length_ratio,
    std::string& message) override;

  /**
   * @brief Cancel the current smoothing operation
   * @return True if cancellation was successful
   */
  bool cancel() override;

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<SmoothPath>::SharedPtr action_client_;
  std::string name_;

  std::mutex goal_mutex_;  // protects goal_handle_
  GoalHandleSmoothPath::SharedPtr goal_handle_;

  // Parameters
  std::string nav2_smoother_action_{"smooth_path"};
  std::string nav2_smoother_name_{"simple_smoother"};
  double max_smoothing_duration_{2.0};
  bool check_for_collisions_{true};
  double action_timeout_{10.0};
};

}  // namespace mbf_nav2_connector

#endif  // MBF_NAV2_CONNECTOR__NAV2_PLAN_REFINER_HPP_
