# MBF Nav2 Connector

This package provides a bridge between Move Base Flex and Nav2 navigation stack. Instead of implementing planners and controllers from scratch, it acts as a connector that forwards:
- MBF planning requests to Nav2's `ComputePathToPose` action
- MBF control requests to Nav2's `FollowPath` action
- MBF plan refinement requests to Nav2's `SmoothPath` action

This allows you to use the MBF framework and interfaces while leveraging Nav2's navigation capabilities.

<img width="1281" height="591" alt="image" src="https://github.com/user-attachments/assets/2364e224-7cd0-451e-a396-295489aea58b" />

## Features

- **Easy integration**: Simply configure MBF to use these plugins and point to your Nav2 action servers
- **Leverage existing Nav2 infrastructure**: Use Nav2's well-tested planners and controllers
- **MBF flexibility**: Benefit from MBF's map-agnostic architecture. Switch seamlessly between, e.g., mesh-based and costmap navigation

## Compatibility

| ROS 2 | OS | Architecture | Build |
|-------|----|--------------|-------|
| Humble | Ubuntu 22.04 | x86\_64 | [![ros2-humble build](https://img.shields.io/github/check-runs/amock/mbf_nav2_connector/main?checkName=ros2-humble%20%2F%20build)](https://github.com/amock/mbf_nav2_connector/actions/workflows/ros2_humble.yml) |
| Jazzy | Ubuntu 24.04 | x86\_64 | [![ros2-jazzy build](https://img.shields.io/github/check-runs/amock/mbf_nav2_connector/main?checkName=ros2-jazzy%20%2F%20build)](https://github.com/amock/mbf_nav2_connector/actions/workflows/ros2_jazzy.yml) |
| Lyrical | Ubuntu 26.04 | x86\_64 | [![ros2-lyrical build](https://img.shields.io/github/check-runs/amock/mbf_nav2_connector/main?checkName=ros2-lyrical%20%2F%20build)](https://github.com/amock/mbf_nav2_connector/actions/workflows/ros2_lyrical.yml) |

## Dependencies

- ROS 2 (Humble, Jazzy or Lyrical)
- Move Base Flex >= 1.3.0 (mbf_simple_core, mbf_simple_nav, mbf_msgs, mbf_utility)
- Nav2 (nav2_msgs)
- Standard ROS 2 packages (rclcpp, geometry_msgs, nav_msgs, tf2)

## Building

The required version of Move Base Flex has to be built from source, see `source_dependencies.yaml`:

```bash
mkdir -p ~/mbf_nav2_ws/src && cd ~/mbf_nav2_ws
git clone https://github.com/amock/mbf_nav2_connector.git src/mbf_nav2_connector
vcs import src < src/mbf_nav2_connector/source_dependencies.yaml
rosdep install -y --ignore-src --from-paths $(colcon list -p --packages-up-to mbf_nav2_connector)
colcon build --packages-up-to mbf_nav2_connector
source install/setup.bash
```

## Usage

### Prerequisites

Make sure the Nav2 navigation stack is running. To use the plan refiner, set `robot_base_frame` of Nav2's `smoother_server` to a frame that exists on your robot. Otherwise the collision check fails.

### Configure MBF

The package includes an example configuration in `config/mbf_nav2_connector.yaml`:

```yaml
mbf_nav2:
  ros__parameters:
    planners: ["nav2_planner"]
    controllers: ["nav2_controller"]
    plan_refiners: ["nav2_refiner"]
    refiner_max_retries: 3
    
    # Nav2 Planner Plugin
    nav2_planner:
      type: "mbf_nav2_connector::Nav2Planner"
      nav2_planner_action: "compute_path_to_pose"
      nav2_planner_name: "GridBased" # this is the connection to the actual plugin
      action_timeout: 30.0
    
    # Nav2 Controller Plugin
    nav2_controller:
      type: "mbf_nav2_connector::Nav2Controller"
      nav2_controller_action: "follow_path"
      nav2_controller_name: "FollowPath" # this is the connection to the actual plugin
      action_timeout: 60.0
    
    # Nav2 Plan Refiner Plugin
    nav2_refiner:
      type: "mbf_nav2_connector::Nav2PlanRefiner"
      nav2_smoother_action: "smooth_path"
      nav2_smoother_name: "simple_smoother" # this is the connection to the actual plugin
      max_smoothing_duration: 2.0
      check_for_collisions: true
      action_timeout: 10.0
```

Make sure the Nav2 actions and plugin names exist, and that `robot_frame`, `global_frame` and `odom_topic` in the same file match your robot.

### Launch MBF Connector

```bash
ros2 launch mbf_nav2_connector mbf_nav2_connector.launch.py use_sim_time:=false
```

In simulation, use `use_sim_time:=true` (default).

## Architecture

```
MBF Actions → Nav2Planner/Nav2PlanRefiner/Nav2Controller Plugins → Nav2 Action Servers
```

1. MBF receives a navigation request (get_path, refine_path, exe_path, or move_base)
2. MBF calls the configured planner/refiner/controller plugin
3. The plugin converts the request and forwards it to Nav2's action servers
4. Nav2 processes the request using its configured planners/smoothers/controllers
5. Results are converted back and returned to MBF
6. MBF returns the result to the original caller

## Limitations

- Nav2 must be running and configured separately
- Additional layer of abstraction may add slight latency
- Some Nav2-specific features might not map directly to MBF interfaces
- The controller plugin returns zero velocities since Nav2 handles velocity commands internally

## How to solve this properly

This repo simply connects MBF to Nav2 by forwarding action calls. This results in the limitations that were already known before starting this project. It is not intended to be the final solution, but rather a quickly developed proof of concept to demonstrate the potential compatibility between MBF and Nav2.
Our actual goal is to implement `mbf_nav2` in a way that follows the concepts of [MeshNav](https://github.com/naturerobots/mesh_navigation):

* Maintain the Nav2 costmap similarly to the MeshMap
* Load the existing Nav2 plugins for planning and control

This approach would most closely mirror what MeshNav does and would provide full compatibility with Nav2 planners and controllers. Once this is completed, we will have identical interfaces for MeshNav and Nav2, enabling easier switching between maps, planner strategies, and controller strategies depending on the environment or overall [context](https://ieeexplore.ieee.org/abstract/document/10812052).

Contributions are welcome. If you are interested in helping implement this, feel free to reach out. It is possible that we are already working on it in the background.
