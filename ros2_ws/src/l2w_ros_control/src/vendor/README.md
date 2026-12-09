# Vendor SDK adapter — blocked, not fabricated

The bridge talks to the body only through `include/l2w_ros_control/l2w_sdk.hpp`.
The production adapter (`robot_sdk::SDKClient`) is **not implemented** in this
increment. As of 2026-12-09:

- The vendor ships only a C++17 SDK (UDP 8082 / WebSocket 8081); no headers or
  binaries are present in this repository. The public developer docs are
  available (fetched 2026-12-09; links in `docs/l2w_bringup.md`), but they do not
  include the SDK archive or licence terms.
- The SDK licence / access terms are undocumented.
- `DeviceType` and the firmware version of the delivered base L2-W are unknown.
- The base L2-W is documented as having a stereo camera, one IMU and a front
  fill light. The camera topic table is **L2-W Ultra only**, so the base camera
  transport, topic and rate remain unstated; there is no base 3D LiDAR/GPS/RTK.
- The `OnMcData` stamp unit is nanoseconds, but its epoch (Unix vs controller
  uptime) is not documented. `/l2w/odometry` copies it into `header.stamp`
  unchanged; the adapter must record which epoch the firmware uses.
- The vendor wire format (frame header, length, checksum, byte order, heartbeat
  values) is not published. The `L2W1` codec is an ONS2 test envelope only.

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
| `moveVelocity` | `MoveVelocity(x, y, yaw)`; send at 10–20 Hz, explicit zero, reject NaN/inf |
| `softEmergencyStop` | `SoftEmergencyStop` (not gated by control authority) |
| `standUp` / `balanceStandUp` | `StandUp` / `BalanceStandUp` |
| `setMotionMode` | posture/gait calls; `Gait` only for wheeled L2/L2_ULTRA; unsupported modes must return `UnsupportedDeviceOperation` |
| callbacks | `OnMcData`, `OnRobotStateData`, `OnFaultData`, `OnControlLost`, `OnControlAvailable` |

Documented `std::error_code` mapping (vendor → `SdkResult`):

| Vendor | `SdkResult` |
| --- | --- |
| `Errc::Success` (0) | `Ok` |
| `std::errc::invalid_argument` | `InvalidArgument` |
| `std::errc::not_connected` | `NotConnected` |
| `std::errc::timed_out` | `Timeout` |
| `std::errc::operation_in_progress` | `OperationInProgress` |
| `Errc::ShakeHandFailed` | `ShakeHandFailed` |
| `Errc::ProtocolMismatch` | `ProtocolMismatch` |
| `Errc::ControlledDenial` | `ControlledDenial` |
| `Errc::ConnectFailed` | `ConnectFailed` |
| `Errc::UnsupportedDeviceOperation` | `UnsupportedDeviceOperation` |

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
