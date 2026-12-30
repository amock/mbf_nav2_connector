#ifndef MBF_NAV2_CONNECTOR__ERROR_MAPPING_HPP_
#define MBF_NAV2_CONNECTOR__ERROR_MAPPING_HPP_

#include <cstdint>
#include <string>

#include "mbf_msgs/action/exe_path.hpp"
#include "mbf_msgs/action/get_path.hpp"
#include "mbf_msgs/action/refine_path.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "nav2_msgs/action/smooth_path.hpp"

// MBF_NAV2_CONNECTOR_HAS_ERROR_CODES is set in the CMakeLists.txt. Nav2 on Humble does not report
// error codes, so every error is a FAILURE there.

namespace mbf_nav2_connector
{

/**
 * @brief Translates errors of Nav2's ComputePathToPose action to MBF's GetPath action
 */
class PlannerErrorMapping
{
public:
  using Nav2 = nav2_msgs::action::ComputePathToPose::Result;
  using Mbf = mbf_msgs::action::GetPath::Result;

#ifdef MBF_NAV2_CONNECTOR_HAS_ERROR_CODES
  static uint32_t outcome(const Nav2& result)
  {
    switch (result.error_code) {
      case Nav2::INVALID_PLANNER:   return Mbf::INVALID_PLUGIN;
      case Nav2::TF_ERROR:          return Mbf::TF_ERROR;
      case Nav2::START_OUTSIDE_MAP: return Mbf::OUT_OF_MAP;
      case Nav2::GOAL_OUTSIDE_MAP:  return Mbf::OUT_OF_MAP;
      case Nav2::START_OCCUPIED:    return Mbf::BLOCKED_START;
      case Nav2::GOAL_OCCUPIED:     return Mbf::BLOCKED_GOAL;
      case Nav2::TIMEOUT:           return Mbf::PAT_EXCEEDED;
      case Nav2::NO_VALID_PATH:     return Mbf::NO_PATH_FOUND;
      default:                      return Mbf::FAILURE;
    }
  }
  static std::string message(const Nav2& result)
  {
    const std::string text = "Planning was aborted (Nav2 error " + std::to_string(result.error_code) + ")";
    return result.error_msg.empty() ? text : text + ": " + result.error_msg;  // often empty on Jazzy
  }
#else
  static uint32_t outcome(const Nav2&) { return Mbf::FAILURE; }
  static std::string message(const Nav2&) { return "Planning was aborted"; }
#endif
};

/**
 * @brief Translates errors of Nav2's FollowPath action to MBF's ExePath action
 */
class ControllerErrorMapping
{
public:
  using Nav2 = nav2_msgs::action::FollowPath::Result;
  using Mbf = mbf_msgs::action::ExePath::Result;

#ifdef MBF_NAV2_CONNECTOR_HAS_ERROR_CODES
  static uint32_t outcome(const Nav2& result)
  {
    switch (result.error_code) {
      case Nav2::INVALID_CONTROLLER:      return Mbf::INVALID_PLUGIN;
      case Nav2::TF_ERROR:                return Mbf::TF_ERROR;
      case Nav2::INVALID_PATH:            return Mbf::INVALID_PATH;
      case Nav2::PATIENCE_EXCEEDED:       return Mbf::PAT_EXCEEDED;
      case Nav2::FAILED_TO_MAKE_PROGRESS: return Mbf::ROBOT_STUCK;
      case Nav2::NO_VALID_CONTROL:        return Mbf::NO_VALID_CMD;
      default:                            return Mbf::FAILURE;
    }
  }
  static std::string message(const Nav2& result)
  {
    const std::string text = "Path following was aborted (Nav2 error " + std::to_string(result.error_code) + ")";
    return result.error_msg.empty() ? text : text + ": " + result.error_msg;  // often empty on Jazzy
  }
#else
  static uint32_t outcome(const Nav2&) { return Mbf::FAILURE; }
  static std::string message(const Nav2&) { return "Path following was aborted"; }
#endif
};

/**
 * @brief Translates errors of Nav2's SmoothPath action to MBF's RefinePath action
 */
class PlanRefinerErrorMapping
{
public:
  using Nav2 = nav2_msgs::action::SmoothPath::Result;
  using Mbf = mbf_msgs::action::RefinePath::Result;

  // MBF has no codes that match the ones of Nav2, the message tells what happened
  static uint32_t outcome(const Nav2&) { return Mbf::FAILURE; }
#ifdef MBF_NAV2_CONNECTOR_HAS_ERROR_CODES
  static std::string message(const Nav2& result)
  {
    const std::string text = "Smoothing was aborted (Nav2 error " + std::to_string(result.error_code) + ")";
    return result.error_msg.empty() ? text : text + ": " + result.error_msg;  // often empty on Jazzy
  }
#else
  static std::string message(const Nav2&) { return "Smoothing was aborted"; }
#endif
};

}  // namespace mbf_nav2_connector

#endif  // MBF_NAV2_CONNECTOR__ERROR_MAPPING_HPP_
