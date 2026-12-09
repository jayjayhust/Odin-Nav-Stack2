# 钢镚 L2-W body support — bring-up record (2026-12-09)

This page records what the L2-W body-support track (§3.0 of
[ROADMAP](ROADMAP.md)) implements, what is synthetic, what the vendor docs
actually state, and what is still blocked on the delivered robot. It
deliberately separates **host-verified**, **mock-only**, **doc-backed** and
**unverified** work.

The deployment shape is ONS2, not a separate project: an Odin1 sensor/compute
unit is mounted on a Genisom L2-W body, and the existing profile-driven
`ons2_bringup` + NeuPAN stack is reused. L2-W sits beside `go2`, `sw01` and
`dobot_lumo` as another body under `robots/`.

Contents:

- [What landed](#what-landed)
- [Evidence: verified vs mock vs hardware](#evidence-verified-vs-mock-vs-hardware)
- [Vendor documentation record (2026-12-09)](#vendor-documentation-record-2026-12-09)
- [What is mock or synthetic](#what-is-mock-or-synthetic)
- [What the vendor docs do not define](#what-the-vendor-docs-do-not-define)
- [Alignment with existing ONS2 body integration](#alignment-with-existing-ons2-body-integration)
- [Build and test](#build-and-test)
- [Run the mock bridge](#run-the-mock-bridge)
- [Delivery-unit checklist](#delivery-unit-checklist)
- [Deliberate non-goals of this increment](#deliberate-non-goals-of-this-increment)

## What landed

| Area | File(s) | State |
| --- | --- | --- |
| Profile | `robots/l2w/robot.yaml` | Base L2-W (`ZSXG07`); documented stereo camera + IMU + fill light; no base LiDAR/GPS/RTK/fisheye/mic; `DeviceType L2` expected but unconfirmed; `dino_v3` unconfigured; terrain node disabled |
| SDK seam | `ros2_ws/src/l2w_ros_control/include/l2w_ros_control/l2w_sdk.hpp` | Documented call surface only; callbacks are non-blocking by contract |
| Loopback codec | `l2w_protocol.*` | ONS2 test envelope aligned with the documented `MotionData` fields, **not** the vendor wire protocol |
| Mock SDK | `l2w_mock_sdk.*` | Synthetic 50 Hz `McData`, planar point-robot integration, optional UDP loopback |
| Control state machine | `l2w_bridge.*`, `l2w_node.cpp` | TakeControl lifecycle, watchdog, fault/e-stop/control-loss gating, posture gate, clamping, 20 Hz `MoveVelocity` cadence, explicit zero velocity; SDK calls run on a dedicated control thread, never in an executor callback |
| Odometry + TF | `l2w_node.cpp` | `nav_msgs/Odometry` (linear + angular body twist) + `odom -> base_link`, always `anchored=false`; `RobotState` mirrored as JSON |
| ROS 2 packaging | `package.xml`, `CMakeLists.txt`, launch, config | ament package, optional vendor SDK probe, gtest + pytest |
| Bringup hook | `robots/l2w/robot.yaml` → `bridge.ros2` | Included by `ons2_bringup` through the same `bridge_launch_file()` path as `sw01`; no parallel stack |

## Evidence: verified vs mock vs hardware

| Claim | Evidence |
| --- | --- |
| The package builds | `colcon build` on ROS 2 **Humble** x86_64 host, warnings-as-configured, PASS |
| Core tests pass | 20 gtest cases + 4 pytest cases, 0 failures (see below) |
| Codec rejects corruption/truncation | gtest `L2wProtocol.RejectsCorruptionAndTruncation` |
| UDP loopback carries the documented fields | gtest binds a real UDP socket on 127.0.0.1 and decodes the mock frame |
| Gating rules work | gtest: StandUp before drive, clamp, watchdog zero, fault zero, e-stop zero, control-loss zero (latch consumed by one zero, then resumes), invalid command zero, stale gate |
| `MoveVelocity` cadence is bounded | gtest `L2wCadence.ThrottlesMoveVelocityToConfiguredRate`; production profile uses 20 Hz, inside the documented 10–20 Hz window |
| Gait capability follows device type | gtest: supported for L2/L2_ULTRA, rejected for L2F/UNKNOWN |
| Odom/TF chain works at runtime | mock node under ROS 2: after `cmd_vel x=0.3, wz=0.1`, `/l2w/odometry` moved to (0.60, 0.06) in `odom`/`base_link`; header stamped with wall-clock time; `SIGINT` exits 0 |
| Vendor backend without adapter is honest | node with `backend:=vendor` publishes `valid:false`, `last_reason:"not_available"` |
| **Hardware UDP/WebSocket link** | **Unverified — needs the delivered unit and the vendor SDK** |
| **Vendor `SDKClient` adapter** | **Not written — blocked on SDK headers and licence terms** |
| **ROS 1 front end** | **Not in this increment — only ROS 2 exists**; the core is ROS-agnostic |
| **Jetson/Jazzy build** | **Unverified**; only Humble x86_64 was built here |
| **Real odometry drift, TF vs MindSLAM** | **Unverified**; requires the robot |

## Vendor documentation record (2026-12-09)

All facts below are transcribed from the public Genisom L2 developer docs above
(`https://eai.genisomai.com/genisomai/developer/docs/...`). They are
documentation facts, not measurements on a delivered unit.

### Base L2-W vs L2-W Ultra

| Item | L2-W (base, `ZSXG07`) | L2-W Ultra (`ZSXG09`) |
| --- | --- | --- |
| Stereo camera | Yes (`双目相机`) | Yes |
| IMU | 1 | 1 |
| Front fill light | 1 | 1 |
| Surround fisheye array | No | 4 cameras |
| 3D LiDAR | No | Standard |
| GPS/RTK | No | Standard; two RTK connectors |
| Microphone/speaker | No | Yes |
| Hard e-stop | No (remote-controller e-stop only) | Yes |
| Compute | 8-core CPU | 8-core CPU + 6-core CPU (80 TOPS) |
| DOF | 16 (12 leg + 4 wheel) | 16 (12 leg + 4 wheel) |
| Standing / lying size | 765 × 480 × 500 mm / 785 × 580 × 195 mm | 765 × 480 × 510 mm / 785 × 580 × 210 mm |
| Mass | 27.6 kg | 28.6 kg |
| Max speed, no load | 3.7 m/s | 3.7 m/s |
| Payload | 16 kg | 16 kg |
| Battery | 14 Ah / 705.6 Wh / 4.5 kg | same family |
| Stair height | 25 cm | 25 cm |
| Ingress protection | Body IP66 / wheel hub IP67 | Body IP66 / wheel hub IP67 |

The camera **topic** page is explicitly marked “以下配置适用于 L2-W Ultra”. It
documents Ultra streams such as `/front_stereo_camera/left/nv12` (NV12
1920×1080), `/front_stereo_camera/nv12` (stitched NV12 3840×1080),
`/front_stereo_camera/left/rgb` (1920×1080), JPEG variants, and
`/surround_camera/*` (marked “环视特有”). It gives **no model, FPS, FOV,
interface or base-model topic** for the base L2-W camera. Therefore the base
profile records “stereo camera present” but leaves the stream unbound, and
`dino_v3` stays `unconfigured`.

Also documented: M14 18PIN (PPS, 1000M Ethernet, VBAT ≤100 W, RS485, UART),
M12 17PIN (SBUS, UART, 1000M Ethernet, 24 V ≤100 W), two USB-C 5 V/1 A ports,
a SIM slot, and an upper-deck rail with 210 × 192 × 300 mm usable space for the
Odin1 unit. No ultrasonic, collision, foot-force sensor or joint-encoder
resolution is documented; joint data is exposed as `JointStateData`
(`names`/`positions`/`velocities`/`efforts`) with encoder fault codes.

### SDK connection

- `robot_sdk::SDKClient`; Ubuntu 22.04, C++17, GCC 11.4, CMake ≥3.8.
- Default transport is UDP port **8082**. WebSocket port **8081** is used only
  when `TransportProtocol::WebSocket` is selected.
- `Connect(ip, port, block, handler)` performs the handshake. The handshake
  payload is internal to the SDK and is not documented.
- `ConnectionConfig.connect_timeout_ms` default 5000 ms, minimum 500 ms.
  `auto_reconnect` default false; `reconnect_interval_ms` default 1000 ms,
  minimum 500 ms, and only used when auto-reconnect is true.
- Connection states: `DISCONNECTING`, `DISCONNECTED`, `CONNECTING`,
  `HANDSHAKING`, `CONNECTED`, `RECONNECTING`.
- `DeviceType`: point-foot L2 → `L2F`; **L2-W wheeled → `L2`**; L2-W Ultra →
  `L2_ULTRA`; `UNKNOWN` before handshake / after disconnect.

### Data streams

| Stream | Enable | Rate |
| --- | --- | --- |
| `OnRobotStateData` (`RobotState`) | always | about 1 Hz |
| `OnMcData` (`MotionData`) | `SetMcConfig(true)` | about 50 Hz |
| `OnImuData` | `SetImuConfig(freq)` | 0–100 Hz; 0 disables |
| `OnLuxData` | `SetLuxConfig(true)` | about 1 Hz |
| `OnSpeedData` | `SetSpeedReportConfig(true, freq)` | 1–50 Hz |
| `OnJointStateData` | `SetJointStateConfig(true)` | on configuration |
| `OnFaultData` | always | on fault change |

`MotionData` fields: `quat[4]` (w, x, y, z), `v_world[3]` (m/s),
`position[3]` (m), `omega_world[3]` (rad/s), `v_body[3]` (m/s),
`omega_body[3]` (rad/s), `time_stamp` (nanoseconds). The docs say only
“纳秒时间戳”; the **epoch is not documented** (Unix vs controller uptime is
unknown). The bridge maps it 1:1 into `header.stamp` and must confirm the epoch
on the unit. `RobotState` also carries fill-light, charging, speed level,
software/hardware e-stop, machine status, battery, speed, mileage and joint
temperature fields; this increment surfaces the subset needed for gating.

### Motion commands and preconditions

- `Move(left_right, forward_back, yaw)` uses normalized −1…1, positive
  left/forward/left-yaw. Continuous sends at **10–20 Hz**; stop with an explicit
  `Move(0, 0, 0)`, not by stopping the application loop.
- `MoveVelocity(x, y, yaw)` uses physical units in the body frame: x m/s
  forward, y m/s left, yaw rad/s right-hand about the body vertical. Continuous
  sends at **10–20 Hz**. NaN/inf returns `std::errc::invalid_argument`. There is
  no dedicated control ack; use `OnSpeedData` to see the reported speed.
- `PosMove` requires `PosControl()` and `motion_status == POS_CONTROL`.
- `Turn`, `ControlHead` and `HighLowStance` require `BalanceStandUp()` and
  `motion_status == BALANCE_STAND`.
- `SetSpeed(1|2|3)` selects low/medium/high; default is low; the level caps
  `Move()` speed and a move-timeout guard remains active.
- `Gait` is documented for wheeled device types only (L2-W / L2-W Ultra);
  point-foot L2 rejects it. `Climb`, `Slim`, `SkWalk` and `Sand` are unsupported
  on all L2 types.

### Control authority, emergency stop and errors

- Only one client holds ordinary control. A client without control can still
  receive state and faults but cannot command posture, motion, tasks or device
  control.
- The first client to finish the handshake may become controller, but the app
  must still read `control_source`. On App takeover the SDK receives
  `OnControlLost()`; stop ordinary commands immediately. `OnControlAvailable()`
  means the worker may request control again. `OnTakeControlAck` with
  `error_code == 0` confirms success. Stop motion before `ReleaseControl()` on
  exit.
- `SoftEmergencyStop` is not gated by control authority; the hard e-stop is
  L2-W Ultra only. Base L2-W relies on the remote-controller e-stop.
- Documented error codes: `Errc::Success` (0), `std::errc::invalid_argument`,
  `std::errc::not_connected`, `std::errc::timed_out`,
  `std::errc::operation_in_progress`, `Errc::ShakeHandFailed`,
  `Errc::ProtocolMismatch`, `Errc::ControlledDenial`, `Errc::ConnectFailed`,
  `Errc::UnsupportedDeviceOperation`.

### What is *not* documented

There is **no vendor wire-format specification**: no frame header, length field,
checksum/CRC, byte order, heartbeat interval/timeout value, handshake bytes or
port-level state machine. The `L2W1` codec in this package is therefore an ONS2
test envelope only. It is not the vendor protocol and must never be pointed at
a real robot. A real adapter must call `robot_sdk::SDKClient` (or reverse
engineer the wire format with vendor support) rather than reuse this codec.

## What is mock or synthetic

Everything below runs **without a robot** and must not be read as hardware
behaviour:

1. `backend:=mock` generates `OnMcData`-shaped samples at 50 Hz itself. The
   vendor SDK is not involved.
2. The mock integrates `MoveVelocity(x, y, yaw)` with a planar point-robot model
   (`x += cos(yaw)·vx − sin(yaw)·vy`, etc.) and copies `yaw_rate` into both
   angular-velocity triples. The real robot's odometry is not this model.
3. The mock jumps `StandUp` straight to `MOTION_STATUS_WALK`. A real `StandUp`
   is a multi-step posture transition that must be confirmed from `RobotState`.
4. The loopback frame layout (`L2W1 | version | type | seq | len | payload | crc32`)
   is an ONS2-internal test envelope. Its payload now mirrors the documented
   `MotionData` field set (including `omega_world`/`omega_body`), but the frame
   itself is not the vendor wire format.
5. Battery, joint temperatures and firmware fields are synthetic constants.
6. `max_linear_vel`, `max_angular_vel`, footprint and mount offsets in the
   profile are operational placeholders, not measurements. The vendor’s 3.7 m/s
   figure is a no-load hardware maximum, not a safe navigation setpoint.
7. The documented base sensor fit (stereo camera, IMU, fill light) is a product
   statement. No base camera topic, rate or calibration is verified here.

## What the vendor docs do not define

These gaps are why the vendor adapter and the sensor layer are not implemented:

- **SDK access/licence**: public docs exist, but no headers, binaries or
  licence terms are in this repository or delivered with the unit.
- **Wire protocol**: UDP 8082 / WebSocket 8081 are SDK-internal; no frame spec,
  checksum, byte order or heartbeat values.
- **ROS/DDS/Zenoh surface**: none; the adapter is ours.
- **URDF / simulation assets**: none.
- **Base L2-W camera stream**: the camera topic table is Ultra-only. The base
  model’s resolution, FPS, FOV, interface and topic are unstated; `dino_v3`
  stays unconfigured.
- **Base L2-W transport**: SDK pull vs on-robot graph is not stated.
- **`DeviceType` actually enumerated by the delivered L2-W** and its firmware
  version.
- **`OnMcData` stamp epoch**: nanoseconds are documented, the epoch is not.
- **Joint encoder resolution**, ultrasonic/collision/foot-force sensing: not
  documented.

Consequences encoded in the profile: sensor presence/absence is doc-backed but
runtime-unconfirmed; `dino_v3` is unconfigured; `terrain_recognizer.backend` is
empty; no LiDAR/GPS input is invented; `l2w.vendor_sdk.present` stays false.

## Alignment with existing ONS2 body integration

- The robot is added as `robots/l2w/robot.yaml`, the same single-source profile
  used by `go2`, `sw01` and `dobot_lumo`. `scripts/lib/robot_profile.py` reads
  `bridge.common → bridge.native → bridge.ros2` and passes the scalars to the
  bridge launch file.
- `bridge.ros2` points at `l2w_ros_control` / `l2w_control.launch.py`.
  `ons2_bringup/launch/bringup.launch.py` includes it through
  `bridge_launch_file()` / `bridge_launch_arguments()`, exactly like
  `sw01_ros_control`. There is no L2-W-specific bringup entrypoint or duplicate
  navigation stack.
- Navigation keeps using `/odin1/odometry`, `/scan`, `/scan_360` and `/cmd_vel`
  from the ONS2 core. The bridge’s `/l2w/odometry` and `odom -> base_link` are
  vendor dead-reckoning diagnostics only; they do not overwrite MindSLAM’s
  `map` pose.
- The only new pieces are the vendor SDK seam (`l2w_ros_control`), the body
  profile (`robots/l2w`), and this body-specific record. No new top-level stack,
  workspace, or launcher script was added.

## Build and test

```bash
# ROS 2 (replace humble with jazzy on the Jetson)
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --packages-select l2w_ros_control
colcon test  --packages-select l2w_ros_control
colcon test-result --verbose
```

Observed on this host (2026-12-09): build PASS; gtest 20/20
(`L2wProtocol` 5, `BridgeFixture` 10 incl. invalid-command, `L2wCadence` 1,
`L2wTypes` 2, `L2wKinematics` 2), pytest 4/4 — **24 checks, 0 failures**.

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

The same bridge is included by the shared bringup:

```bash
ros2 launch ons2_bringup bringup.launch.py profile:=robots/l2w/robot.yaml
```

## Delivery-unit checklist

Bring-up order (mirrors the §3.0 acceptance gate):

1. Confirm the enumerated `DeviceType` (expected `L2`, not `L2F`/`L2_ULTRA`)
   and firmware version; set `l2w.device_type_confirmed` and
   `compatibility_checked` only after it passes.
2. Confirm which sensor streams the base unit actually exposes and their
   transport; fill `sensors.runtime` and bind a base camera topic only if one is
   observed. If no usable forward stream is exposed, leave `dino_v3`
   unconfigured.
3. Implement `src/vendor/l2w_vendor_sdk.cpp` against the delivered headers
   (mapping table in `ros2_ws/src/l2w_ros_control/src/vendor/README.md`), then
   build with `-DL2W_WITH_VENDOR_SDK=ON`.
4. Measure footprint, mount offset and speed envelope; replace every
   `PLACEHOLDER` in `robots/l2w/robot.yaml`. Do not raise the 0.6 m/s
   operational clamp to the 3.7 m/s hardware maximum without a supervised test.
5. On the robot: stand/walk and velocity tracking with explicit stop; compare
   `/l2w/odometry` and `odom -> base_link` drift against MindSLAM; only after a
   measured `map -> odom` correction may `odom_anchored` become true.
6. Camera streaming with correct stamps; stair posture entry/exit; software
   e-stop; control-loss handover; confirm the `OnMcData` timestamp epoch.

Record failures against this list; do not mask them with changed fixtures.

## Deliberate non-goals of this increment

- No vendor adapter code (blocked; a fabricated signature would miscompile).
- No ROS 1 node/launch (the core has no ROS dependency, so the port is thin, but
  it was not built here).
- No simulation mesh / URDF (needs the unit's kinematics and extrinsics).
- No base camera driver, no `dino_v3` input source, no LiDAR/GPS integration.
- No NeuPAN tuning copied from another body; planner tuning waits for L2-W
  calibration.
