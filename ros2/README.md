# ROS 2 integration boundary (planned)

This folder documents the optional ROS 2 adapter boundary. It is intentionally not presented as a working ROS package yet: the core simulation is currently a FastAPI/asyncio process and there is no tested ROS distribution, Gazebo world, URDF or bridge implementation in this repository.

## Contract to implement
| Direction | Topic | Type | Frame |
|---|---|---|---|
| ROS -> twin | `/cmd_vel` | `geometry_msgs/msg/Twist` | `base_link` |
| twin -> ROS | `/odom` | `nav_msgs/msg/Odometry` | `odom` -> `base_link` |
| twin -> ROS | `/scan` | `sensor_msgs/msg/LaserScan` | `laser` |
| twin -> ROS | `/tf` | `tf2_msgs/msg/TFMessage` | `map` -> `odom` -> `base_link` |

Use ROS 2 Jazzy on Ubuntu 24.04 as the initial target. Keep ROS imports out of `backend/app`; build the adapter as an independent `colcon` package. Define timestamp conversion, QoS, reconnect behaviour and reset semantics before implementing. Nav2 should be an optional consumer, not a second planner running concurrently with the built-in A*.
