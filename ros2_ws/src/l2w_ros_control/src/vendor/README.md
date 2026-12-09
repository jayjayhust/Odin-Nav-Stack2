# Vendor SDK adapter — blocked, not fabricated

The bridge talks to the body only through `include/l2w_ros_control/l2w_sdk.hpp`.
The production adapter (`robot_sdk::SDKClient`) is **not implemented** in this
increment. As of 2026-12-09:

- The vendor ships only a C++17 SDK (UDP 8082 / WebSocket 8081); no headers or
  binaries are present in this repository.
- The SDK licence / access terms are undocumented.
- `DeviceType` and the firmware version of the delivered base L2-W are unknown.
- 3D LiDAR and GPS/RTK data interfaces are undocumented; the camera transport
  (SDK pull vs on-robot graph) is unstated.
- The `OnMcData` stamp unit is nanoseconds, but its epoch (Unix vs controller
  uptime) is not documented. `/l2w/odometry` copies it into `header.stamp`
  unchanged; the adapter must record which epoch the firmware uses.

`CMakeLists.txt` therefore finds `robot_sdk/sdk_client.hpp` and
`librobot_sdk` with `QUIET`, and builds `src/vendor/l2w_vendor_stub.cpp` when
they are absent. The node then reports `backend_unavailable` and
`valid=false`, exactly like the DINOv3 ONNX Runtime gate.

## What the adapter must implement

Map the documented calls onto `L2Sdk` (names per the L2 developer docs):

| `L2Sdk` | Vendor call |
| --- | --- |
| `connect` | `SDKClient::Connect(host, port, ..., true)` — never from a callback |
| `disconnect` | `SDKClient::Disconnect(true)` |
| `takeControl` / `releaseControl` | `TakeControl` / `ReleaseControl` |
| `setMcConfig` | `SetMcConfig(true)` (≈50 Hz) |
| `moveVelocity` | `MoveVelocity(x, y, yaw)` |
| `softEmergencyStop` | `SoftEmergencyStop` |
| `standUp` / `balanceStandUp` | `StandUp` / `BalanceStandUp` |
| `setMotionMode` | posture/gait calls; unsupported modes must return `UnsupportedDeviceOperation` |
| callbacks | `OnMcData`, `RobotState`, `FaultDatas`, `OnControlLost` |

Rules taken from the roadmap:

1. Never block the SDK I/O thread: callbacks only copy fields into `SdkCallbacks`.
2. `FaultDatas` `Error`/`FatalError` and `software_emergency_status` gate motion.
3. Joint arrays are matched by `names`, never by a fixed index.
4. Firmware/SDK version compatibility is a bring-up check; set
   `BridgeStatus::compatibility_checked` only after it passes.

## How to wire it

1. Drop the vendor SDK into `third_party/genisom/l2_sdk/` (or pass
   `-DL2W_VENDOR_ROOT=<dir>`), containing `include/robot_sdk/*.hpp` and
   `lib/<arch>/librobot_sdk.*`.
2. Implement `src/vendor/l2w_vendor_sdk.cpp` against those headers. Return
   `true` from `vendorSdkCompiled()` and build the adapter there.
3. Reconcile the exact signatures with the delivered headers before enabling
   the CMake branch — the table above is a mapping contract, not a compiled
   declaration.
