# 钢镚 L2-W body support — first increment (2026-12-09)

This page records exactly what the L2-W body-support track (§3.0 of
[ROADMAP](ROADMAP.md)) has implemented, what is synthetic, and what is blocked on
the delivered robot. It deliberately separates **host-verified**, **mock-only**
and **unverified** work.

Contents:

- [What landed](#what-landed)
- [Evidence: verified vs mock vs hardware](#evidence-verified-vs-mock-vs-hardware)
- [What is mock or synthetic](#what-is-mock-or-synthetic)
- [What the vendor docs do not define](#what-the-vendor-docs-do-not-define)
- [Build and test](#build-and-test)
- [Run the mock bridge](#run-the-mock-bridge)
- [Delivery-unit checklist](#delivery-unit-checklist)
- [Deliberate non-goals of this increment](#deliberate-non-goals-of-this-increment)

## What landed

| Area | File(s) | State |
| --- | --- | --- |
| Profile skeleton | `robots/l2w/robot.yaml` | Base L2-W, `DeviceType L2` expected but unconfirmed; every sensor `unknown`; `dino_v3` unconfigured; terrain node disabled |
| SDK seam | `ros2_ws/src/l2w_ros_control/include/l2w_ros_control/l2w_sdk.hpp` | Documented call surface only; callbacks are non-blocking by contract |
| Loopback codec | `l2w_protocol.*` | ONS2 test envelope, **not** the vendor wire protocol |
| Mock SDK | `l2w_mock_sdk.*` | Synthetic 50 Hz `McData`, planar point-robot integration, optional UDP loopback |
| Control state machine | `l2w_bridge.*`, `l2w_node.cpp` | TakeControl lifecycle, watchdog, fault/e-stop/control-loss gating, posture gate, clamping, explicit zero velocity; SDK calls run on a dedicated control thread, never in an executor callback |
| Odometry + TF | `l2w_node.cpp` | `nav_msgs/Odometry` + `odom -> base_link`, always `anchored=false`; `RobotState` mirrored as JSON |
| ROS 2 packaging | `package.xml`, `CMakeLists.txt`, launch, config | ament package, optional vendor SDK probe, gtest + pytest |

## Evidence: verified vs mock vs hardware

| Claim | Evidence |
| --- | --- |
| The package builds | `colcon build` on ROS 2 **Humble** x86_64 host, warnings-as-configured, PASS |
| Core tests pass | 18 gtest cases + 4 pytest cases, 0 failures (see below) |
| Codec rejects corruption/truncation | gtest `L2wProtocol.RejectsCorruptionAndTruncation` |
| UDP loopback carries the documented fields | gtest binds a real UDP socket on 127.0.0.1 and decodes the mock frame |
| Gating rules work | gtest: StandUp before drive, clamp, watchdog zero, fault zero, e-stop zero, control-loss zero (latch consumed by one zero, then resumes), stale gate |
| Odom/TF chain works at runtime | mock node under ROS 2: after `cmd_vel x=0.3, wz=0.1`, `/l2w/odometry` moved to (0.60, 0.06) in `odom`/`base_link`; header stamped with wall-clock time; `SIGINT` exits 0 |
| Vendor backend without adapter is honest | node with `backend:=vendor` publishes `valid:false`, `last_reason:"not_available"` |
| **Hardware UDP/WebSocket link** | **Unverified — needs the delivered unit and the vendor SDK** |
| **Vendor `SDKClient` adapter** | **Not written — blocked on SDK headers and licence terms** |
| **ROS 1 front end** | **Not in this increment — only ROS 2 exists**; the core is ROS-agnostic |
| **Jetson/Jazzy build** | **Unverified**; only Humble x86_64 was built here |
| **Real odometry drift, TF vs MindSLAM** | **Unverified**; requires the robot |

## What is mock or synthetic

Everything below runs **without a robot** and must not be read as hardware
behaviour:

1. `backend:=mock` generates `OnMcData`-shaped samples at 50 Hz itself. The
   vendor SDK is not involved.
2. The mock integrates `MoveVelocity(x, y, yaw)` with a planar point-robot model
   (`x += cos(yaw)·vx − sin(yaw)·vy`, etc.). The real robot's odometry is not
   this model.
3. The mock jumps `StandUp` straight to `MOTION_STATUS_WALK`. A real `StandUp`
   is a multi-step posture transition that must be confirmed from `RobotState`.
4. The loopback frame layout (`L2W1 | version | type | seq | len | payload | crc32`)
   is an ONS2-internal test envelope. The vendor wire format is internal to
   `SDKClient` and is undocumented; never point a robot at this codec.
5. Battery, joint temperatures and firmware fields are synthetic constants.
6. `max_linear_vel`, `max_angular_vel`, footprint and mount offsets in the
   profile are placeholders, not measurements.

## What the vendor docs do not define

These gaps are why the vendor adapter and the sensor layer are not implemented:

- **SDK access/licence**: no headers, binaries or terms in this repository.
- **Wire protocol**: UDP 8082 / WebSocket 8081 are SDK-internal; no frame spec.
- **ROS/DDS/Zenoh surface**: none; the adapter is ours.
- **URDF / simulation assets**: none.
- **Base L2-W sensor fit**: the documented camera table is the Ultra variant
  (`/front_stereo_camera/*`, `/surround_camera/*`); the transport that exposes
  them (SDK pull vs on-robot graph) is unstated. The base unit may expose none of
  it.
- **3D LiDAR and GPS/RTK**: listed on the Ultra; data interfaces undocumented.
- **`DeviceType` actually enumerated by the delivered L2-W** and its firmware
  version.
- **`OnMcData` stamp epoch**: the vendor unit is nanoseconds, but whether it is
  Unix epoch or controller uptime is unstated. `/l2w/odometry` maps it 1:1 into
  `header.stamp`; the adapter must confirm this on the unit.

Consequences encoded in the profile: all sensor capability flags are `unknown`,
`dino_v3` is unconfigured, `terrain_recognizer.backend` is empty (node not
launched), and no LiDAR/GPS input is invented.

## Build and test

```bash
# ROS 2 (replace humble with jazzy on the Jetson)
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --packages-select l2w_ros_control
colcon test  --packages-select l2w_ros_control
colcon test-result --verbose
```

Observed on this host (2026-12-09): build PASS; gtest 18/18
(`L2wProtocol` 5, `BridgeFixture` 9, `L2wTypes` 2, `L2wKinematics` 2),
pytest 4/4 — **22 checks, 0 failures**.

The launch test (`test_l2w_launch.py`) enforces that every scalar in
`bridge.common`/`bridge.native` matches `BRIDGE_PARAMETERS`, so the profile and
the node cannot drift apart silently.

## Run the mock bridge

```bash
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
ros2 run l2w_ros_control l2w_bridge --ros-args -p backend:=mock
# in another shell
ros2 topic echo /l2w/status
ros2 topic echo /l2w/odometry
ros2 run tf2_ros tf2_echo odom base_link
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.2}, angular: {z: 0.1}}"
```

`backend:=vendor` requires the adapter and `host:=<ip>` (or `L2W_ROBOT_IP`). Until
the adapter is compiled in, the node publishes `valid:false` and never moves —
the same rule DINOv3 follows when ONNX Runtime or the model is absent.

## Delivery-unit checklist

Bring-up order (mirrors the §3.0 acceptance gate):

1. Confirm the enumerated `DeviceType` and firmware version; set
   `l2w.device_type_confirmed` and `compatibility_checked` only after it passes.
2. Confirm which sensor streams the base unit actually exposes and their
   transport; fill `sensors.*`. If no forward camera is exposed, leave `dino_v3`
   unconfigured.
3. Implement `src/vendor/l2w_vendor_sdk.cpp` against the delivered headers
   (mapping table in `ros2_ws/src/l2w_ros_control/src/vendor/README.md`), then
   build with `-DL2W_WITH_VENDOR_SDK=ON`.
4. Measure footprint, mount offset and speed envelope; replace every
   `PLACEHOLDER` in `robots/l2w/robot.yaml`.
5. On the robot: stand/walk and velocity tracking with explicit stop; compare
   `/l2w/odometry` and `odom -> base_link` drift against MindSLAM; only after a
   measured `map -> odom` correction may `odom_anchored` become true.
6. Camera streaming with correct stamps; stair posture entry/exit; software
   e-stop; control-loss handover.

Record failures against this list; do not mask them with changed fixtures.

## Deliberate non-goals of this increment

- No vendor adapter code (blocked; a fabricated signature would miscompile).
- No ROS 1 node/launch (the core has no ROS dependency, so the port is thin, but
  it was not built here).
- No simulation mesh / URDF (needs the unit's kinematics and extrinsics).
- No sensor node, no `dino_v3` input source.
