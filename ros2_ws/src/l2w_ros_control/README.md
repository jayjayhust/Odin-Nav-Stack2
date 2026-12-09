# l2w_ros_control

ROS 2 bridge skeleton for the 钢镚 L2-W (智身科技 / Genisom AI) quadruped body:
`/cmd_vel` → vendor motion call, `OnMcData` → `nav_msgs/Odometry` +
`odom -> base_link`, `RobotState` mirror, and the control-lifecycle gating
required by ROADMAP §3.0.

**Read [docs/l2w_bringup.md](../../../docs/l2w_bringup.md) first.** It states
which parts are mock-only, which vendor interfaces are undocumented, and what the
delivered unit must confirm.

## Backends

| `backend` | Meaning |
| --- | --- |
| `mock` (default) | Synthetic 50 Hz `McData` + planar point-robot integration. **Not hardware.** |
| `vendor` | Requires the Genisom L2 adapter (`src/vendor/README.md`). Without it the node publishes `valid:false` and never moves. |

The vendor SDK is probed with `find_path(... QUIET)` / `find_library(... QUIET)`.
The build succeeds without it, following the ONNX Runtime precedent; the adapter
is not implemented yet because the SDK headers and licence terms are unavailable.
The public L2 developer docs are transcribed in `docs/l2w_bringup.md` (fetched
2026-12-09); the base L2-W is documented with a stereo camera, one IMU and a
front fill light, but its camera topic/transport is not published.

## Test

```bash
source /opt/ros/humble/setup.bash   # or jazzy on the Jetson
cd ros2_ws
colcon build --packages-select l2w_ros_control
colcon test  --packages-select l2w_ros_control
colcon test-result --verbose
```

`test_l2w_core` covers the loopback codec (including a real UDP socket), the
control state machine, and the mock kinematics. `test_l2w_launch` enforces that
`robots/l2w/robot.yaml` sets exactly the launch parameters the node declares.

## Topics

| Topic | Type | Notes |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | body frame; clamped, watchdog-guarded |
| `/l2w/odometry` | `nav_msgs/Odometry` | vendor world frame, always unanchored |
| `/tf` | `odom -> base_link` | dead reckoning only; `publish_tf:=false` to disable |
| `/l2w/status` | `std_msgs/String` (JSON) | gating state, counters, sensor honesty flags |
| `/l2w/robot_state` | `std_msgs/String` (JSON) | battery, motion status, control source, joint temps by name |
