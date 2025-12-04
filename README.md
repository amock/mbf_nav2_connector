# MBF Nav2 Connector

A map-less implementation of Move Base Flex (MBF) that forwards planning and control actions to Nav2.

## Overview

This package provides a bridge between Move Base Flex and Nav2 navigation stack. Instead of implementing planners and controllers from scratch, it acts as a connector that forwards:
- MBF planning requests to Nav2's `ComputePathToPose` action
- MBF control requests to Nav2's `FollowPath` action

This allows you to use the MBF framework and interfaces while leveraging Nav2's navigation capabilities.

## Features

- **Map-less MBF implementation**: Unlike mesh_navigation which implements MBF for mesh maps, this package is map-agnostic and delegates to Nav2
- **Nav2 Planner Plugin**: Wraps Nav2's planning action in an MBF AbstractPlanner interface
- **Nav2 Controller Plugin**: Wraps Nav2's path following action in an MBF AbstractController interface
- **Easy integration**: Simply configure MBF to use these plugins and point to your Nav2 action servers

## Dependencies

- ROS 2 (tested on Humble/Iron)
- Move Base Flex (mbf_abstract_core, mbf_msgs, mbf_utility)
- Nav2 (nav2_msgs, nav2_core)
- Standard ROS 2 packages (rclcpp, geometry_msgs, nav_msgs, tf2)

## Building

```bash
cd ~/mbf_nav2_ws
colcon build --packages-select mbf_nav2_connector
source install/setup.bash
```

## Configuration

### Example MBF Configuration

The package includes an example configuration in `config/mbf_nav2_connector.yaml`:

```yaml
mbf_simple_nav:
  ros__parameters:
    planners: ["nav2_planner"]
    controllers: ["nav2_controller"]
    
    nav2_planner:
      plugin: "mbf_nav2_connector::Nav2Planner"
      planner_action_name: "compute_path_to_pose"
      action_timeout: 30.0
    
    nav2_controller:
      plugin: "mbf_nav2_connector::Nav2Controller"
      controller_action_name: "follow_path"
      action_timeout: 60.0
```

### Plugin Parameters

**Nav2Planner:**
- `planner_action_name` (string, default: "compute_path_to_pose"): Name of the Nav2 planner action server
- `action_timeout` (double, default: 30.0): Timeout in seconds for planning requests

**Nav2Controller:**
- `controller_action_name` (string, default: "follow_path"): Name of the Nav2 controller action server
- `action_timeout` (double, default: 60.0): Timeout in seconds for path following

## Usage

### Launch with MBF

```bash
ros2 launch mbf_nav2_connector mbf_nav2_connector.launch.py
```

### Prerequisites

Make sure Nav2 navigation stack is running with the following action servers:
- `/compute_path_to_pose` - Nav2 planner action
- `/follow_path` - Nav2 controller action

You can verify they're available:
```bash
ros2 action list | grep compute_path_to_pose
ros2 action list | grep follow_path
```

### Using MBF Actions

Once launched, you can use standard MBF action interfaces:

**Get a path:**
```bash
ros2 action send_goal /move_base_flex/get_path mbf_msgs/action/GetPath "{target_pose: {header: {frame_id: 'map'}, pose: {position: {x: 1.0, y: 2.0, z: 0.0}}}}"
```

**Execute a path:**
```bash
ros2 action send_goal /move_base_flex/exe_path mbf_msgs/action/ExePath "{path: ...}"
```

**Move to a goal:**
```bash
ros2 action send_goal /move_base_flex/move_base mbf_msgs/action/MoveBase "{target_pose: {header: {frame_id: 'map'}, pose: {position: {x: 1.0, y: 2.0, z: 0.0}}}}"
```

## Architecture

```
MBF Actions → Nav2Planner/Nav2Controller Plugins → Nav2 Action Servers
```

1. MBF receives a navigation request (get_path, exe_path, or move_base)
2. MBF calls the configured planner/controller plugin
3. The plugin converts the request and forwards it to Nav2's action servers
4. Nav2 processes the request using its configured planners/controllers
5. Results are converted back and returned to MBF
6. MBF returns the result to the original caller

## Advantages

- **Leverage existing Nav2 infrastructure**: Use Nav2's well-tested planners and controllers
- **MBF flexibility**: Benefit from MBF's action-based architecture and recovery behaviors
- **Easy migration**: Switch between MBF and pure Nav2 by changing configuration
- **Map-agnostic**: Works with any map representation supported by Nav2

## Limitations

- Nav2 must be running and configured separately
- Additional layer of abstraction may add slight latency
- Some Nav2-specific features might not map directly to MBF interfaces
- The controller plugin returns zero velocities since Nav2 handles velocity commands internally

## Contributing

Contributions are welcome! Please open issues or pull requests.

## License

BSD-3-Clause

## Author

Created for bridging Move Base Flex and Nav2 navigation stacks.
