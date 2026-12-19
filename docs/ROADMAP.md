# ONS2 Roadmap — Pluggable Terrain & Escape Slots

**English** | [中文](ROADMAP.zh-CN.md)

This page tracks the two extension points added on top of the four pluggable slots in
[ONS2_ARCHITECTURE §2](architecture/ONS2_ARCHITECTURE.md): the **terrain-recognizer slot**
(`terrain_recognizer.backend`) and the **escape-policy slot**
(`local_planner.escape_policy.backend`).

Both slots are **opt-in**: a `robot.yaml` that never mentions them keeps `stuck_escape` as the
escape policy and launches no terrain node. §1–§2 describe what is in the tree today, §3 lists
next milestones in increasing scope, and §4 fixes the compatibility rules that must not regress.
§3.0 is the first exception to that scope ordering: 钢镚 L2-W body support is placed first as the
highest-priority track (base model, not the Ultra variant, to keep unit cost down). §3.3 is
promoted ahead of the other forward-looking milestones as the second exception: the MT-Real2Sim
simulation platform is the shared scene-and-mission evidence substrate for §3.4–§3.7.

---

## 1. Status at a glance

Terms used below:

- **In tree** — code exists in the working tree; opt-in, default behaviour unchanged.
- **Sim only** — implemented in the mesh simulator, not on the robot.
- **Stub** — interface and parameters fixed, no verdict emitted.
- **Design only** — described in §3, no code yet.

| Area | State | Gate / evidence | Next step |
|---|---|---|---|
| 钢镚 L2-W platform support, ROS 1 / ROS 2 | **In progress** — ROS 2 bridge skeleton and base-only profile in tree, mock backend only; vendor adapter, DeviceType/firmware and all hardware behaviour unverified; ROS 1 front end not started | 20 gtest + 4 pytest on ROS 2 Humble (package only); no hardware | §3.0 — vendor SDK adapter, Jetson/Jazzy build, measured footprint/extrinsics |
| Terrain slot, ROS 1 | **In tree** — `terrain_recognizer` node and backend factory, `stair_gait` and `ramp_slope` backends, multi-instance `TerrainScene`, legacy `/stair_gait/status` republish | `multifloor/sim/test_recognizers.js`; first `catkin_make` on the Jetson still open | consumer wiring (§3.1.2), per-instance params (§3.1.3) |
| Terrain slot, ROS 2 | **Design only** | — | §3.1.1 |
| `dino_v3` backend | **Stub** — loads parameters, publishes nothing; no shipped profile selects it | abstains with `valid=false`; runtime = ONNX Runtime C++ | §3.1.4 — model artifact, ONNX parity, Jetson benchmark |
| Escape slot | **In tree** — `NeuPAN/neupan/escape_policies/` registry, `stuck_escape`, `null`, compatibility shim; per-robot `escape_policy.yaml` wired through the profile; `control_trace` carries `escape_active` / `escape_count` / `escape_direction`; terrain suppression from `/stair_gait/status` is ROS 1 only | `test_escape_policy_slot.py`; fixture-driven `test_escape_route_gate.cpp` (first build pending) | legacy key retirement (§3.2.2), learned-policy acceptance (§3.2.1) |
| Real2Sim simulation platform — MT-Real2Sim-Tutorial (Isaac Sim 5.1) | **Design only** — external tutorial only; no sim bridge, Go2 sim profile or Real2Sim assets in tree (`MT-Real2Sim-Tutorial/` and `ros2_ws/src/sim_bridge_ros2/` are gitignored) | — | §3.3 — pin upstream, add opt-in Go2 sim profile/bridge, prove one ROS 2 mission replay |
| SimReady import, 3DGS prior, world model, LingBot-Navi adapters | **Design only** | sim probes must return identical verdicts when the new slots are unconfigured | §3.4–§3.7 |
| Cloud map library — georeferenced outdoor/indoor maps, radius fetch, reverse updates | **Design only** — no cloud catalog, georeference schema, radius query, cache or change-upload pipeline in tree; `odin_rtk_fusion` is an uninitialized optional submodule and existing floor maps have per-floor local origins only | — | §3.8 — package/georef schema first, then explicit/radius load, then reviewed reverse updates |

**Validation status.** The escape parity gate is designed to fail on divergence: one fixture,
`multifloor/sim/escape_contract.fixture.json`, is sliced into the JS probe and compiled into the
C++ test. Neither ROS workspace has been built on the development host, and this repository has no
CI that builds or runs them; the first `catkin_make` on the target Jetson is the open build gate.
Hardware behaviour (floor switching, stair test, gait handover) is tracked in the multi-floor
documents, and gait actuation stays off by default.

---

## 2. What is in the tree today

| Slot | Selected by | Reference implementation | Where it runs |
|---|---|---|---|
| Terrain recognizer | `terrain_recognizer.backend` | `stair_gait` (geometric height profile), `ramp_slope` (geometric plane fit) | ROS 1 only — `terrain_recognizer` node, included from `go2.launch` |
| Terrain recognizer, multi-terrain | `terrain_recognizer.instances` | named `(backend, region)` instances of the same backends | ROS 1 only — one node, `/terrain_recognizer/<name>/status` + `/terrain_recognizer/scene` |
| Terrain recognizer (learned) | same keys | `dino_v3` — parameter-loading stub, publishes nothing | ROS 1 only, never selected by a shipped profile |
| Escape policy | `local_planner.escape_policy.backend` | `stuck_escape` (default), `null` | ROS 1 and ROS 2 — inside the NeuPAN node |

### Terrain: package split

- `ros_ws/src/stair_gait` builds `libstair_detector.so` from geometry code with **no**
  `unitree_sdk2` dependency, plus the optional legacy `stair_gait_node` (actuation) when the SDK is
  found. The SDK is found `QUIET`, so a machine without it still builds the library.
- `ros_ws/src/terrain_recognizer` owns the slot: backend factory, the
  `TerrainObservation` / `TerrainScene` messages, per-instance `/terrain_recognizer/<name>/status`
  topics, the `/terrain_recognizer/scene` aggregate, and the legacy JSON republish on
  `/stair_gait/status`. The republish is reduced from forward-corridor instances only, because that
  is the topic NeuPAN's `stair_suppress_enable` gate reads.

### Escape: module move

- `NeuPAN/neupan/escape_policies/` holds the contract (`EscapePolicy`, `EscapeDecision`,
  `as_escape_policy`), the registry (`register_escape_policy` / `create_escape_policy`), the
  reference `stuck_escape`, and `null`.
- `NeuPAN/neupan/util/stuck_escape.py` is a deprecated shim, so the simulation benchmark and the
  existing unit tests import unchanged.

---

## 3. Next milestones

### 3.0 Quadruped body support — 钢镚 L2-W (智身科技 / Genisom AI)

Highest-priority track. Target is the base **L2-W**, not the **Ultra** variant, to keep unit cost
down. Source: [L2 developer docs](https://eai.genisomai.com/genisomai/developer/docs/directory-mx4d7owy-3wisze)
(product/spec, accessories, hardware interfaces, SDK quick start/control flow/connection/robot
control/data/callbacks and camera-topic pages, re-read 2026-12-09). What the docs confirm: a
C++17 SDK (`robot_sdk::SDKClient`, `include/robot_sdk/*.hpp`, `lib/x86_64` and `lib/aarch64`)
built with Ubuntu 22.04, GCC 11.4, CMake ≥3.8 and Boost 1.74; default transport UDP 8082,
WebSocket 8081; device types `L2`, `L2F` and `L2_ULTRA`; pull-style control (`TakeControl` /
`ReleaseControl`), `SoftEmergencyStop`, postures, `Move` / `MoveVelocity` / `PosMove`, data
callbacks, recharge/undock tasks, and camera topic names (documented on the Ultra page). Treat
the SDK surface as common across these device types, but do not assume the Ultra sensor fit on
the base L2-W; the documented base set is a stereo camera, one IMU and a front fill light, which
the delivered unit still has to confirm. Confirm `DeviceType` and firmware during bring-up.
What the docs do **not** document: a ROS 1/ROS 2,
Zenoh or DDS surface, a ROS driver, a URDF or simulation assets, or SDK licence/access terms. The
ROS adapter is therefore ours to write, and no item below may assume the robot already runs ROS.

**Status (2026-12-09): in progress — mock-only bridge in tree, no hardware validation.**
`l2w_ros_control` (ROS 2) is included through `robots/l2w/robot.yaml` → `bridge.ros2`, the same
profile/bringup path as `sw01` and `go2`; it is not a separate stack. Landed so far:

- SDK seam and bridge skeleton: `L2Sdk` abstraction, mock backend (synthetic 50 Hz `McData` plus
  planar integration) and a vendor stub that reports `backend_unavailable` / `valid=false` when the
  vendor SDK is absent. Control-lifecycle gating, command watchdog, explicit zero on stop and a
  worker for synchronous calls are in place; only the mock path is exercised.
- State and odometry: `OnMcData`-shaped samples publish `nav_msgs/Odometry` and
  `odom → base_link`, always unanchored; twist carries body linear and angular velocity.
- Motion interface: `/cmd_vel` → `MoveVelocity`, clamped and watch-dogged, with NaN/inf rejection,
  documented 10–20 Hz send cadence (`move_rate_hz`, default 20), posture gating and documented
  error-code categories.
- Profile: base-only sensor presence/spec, SDK doc links, placeholder speed envelope
  (0.6 m/s operational clamp vs. the vendor's 3.7 m/s no-load maximum) and footprint/extrinsics
  PLACEHOLDER; `terrain_recognizer.backend` empty and `dino_v3` unconfigured.
- Tests: 20 gtest + 4 pytest, run by building only this package on ROS 2 Humble; the full
  `ros2_ws` and the Jazzy-on-Jetson build are still open.

**Documented basis vs. still unknown.** The docs now state the base L2-W sensor fit (stereo camera,
one IMU, front fill light; no 3D LiDAR, GPS/RTK, surround fisheye, microphone/speaker or hard
e-stop — those are Ultra-only), the 8-core CPU and 16 DOF, plus the SDK ports, callback rates,
`MotionData` fields, command preconditions, control authority, soft e-stop and error-code names.
Still undocumented: the wire format (frame header, length, checksum, byte order, heartbeat
intervals), the `McData` timestamp epoch (only the nanosecond unit is stated), the base camera
stream topic/interface/rate/transport (the published camera table is Ultra-only), the delivered
unit's `DeviceType` and firmware, and the SDK archive/licence. `L2W1` remains an ONS2 loopback test
envelope, not the vendor wire format. Unverified until hardware: vendor adapter over real
UDP/WebSocket, Jetson/Jazzy build, camera transport, footprint/extrinsics/speed envelope,
odometry/TF drift against MindSLAM, stair posture, software e-stop and control-loss handover.

1. **SDK bring-up and a bridge of our own.** Wrap `SDKClient` in one node with ROS 1 and ROS 2
   front ends, selected through the same per-robot profile path as the Go2 and Dobot bridges. The
   bridge owns the control lifecycle (`TakeControl` before the first command, `ReleaseControl` on
   shutdown, `OnControlLost` → zero velocity), a command watchdog, and a worker thread for every
   synchronous SDK call: the doc forbids blocking the SDK I/O thread from a callback, so
   `Connect(..., true)`, `Disconnect(true)` and `timeout_ms > 0` calls must never run inside one.
   Motion is gated on `FaultDatas` (`FatalError` / `Error` → stop and zero velocity) and on
   `RobotState::software_emergency_status`; firmware/SDK version compatibility is a bring-up
   check, not an assumption.
2. **State, odometry and TF.** `OnMcData` (50 Hz after `SetMcConfig(true)`) carries a w-x-y-z
   quaternion, world and body velocities, world position and a nanosecond stamp. Publish
   `nav_msgs/Odometry` and the `odom → base_link` transform from it, but keep the vendor world
   frame as dead reckoning: the doc defines no map anchor and no covariance, so it must not
   overwrite the `map`-frame pose owned by Odin1 MindSLAM. Mirror battery, motion status, joint
   temperatures and control source from `RobotState`; label odometry unanchored until a
   `map → odom` correction is measured on the robot.
3. **Motion control surface.** Map body-frame `/cmd_vel` to `MoveVelocity(x, y, yaw)`; keep
   `Move`'s normalised `[-1, 1]` interface for teleop only, since its speed is capped by the
   current `SetSpeed` level. Postures are prerequisites: `StandUp` and confirm
   `MOTION_STATUS_WALK` before driving, `BalanceStandUp` and confirm
   `MOTION_STATUS_BALANCE_STAND` before `Turn`, `ControlHead` or `HighLowStance`. `Stair`,
   `Crawl`, `CrawlWalk`, `PosControl` and `Locked` are supported; `Climb`, `Slim`, `SkWalk` and
   `Sand` return `UnsupportedDeviceOperation` on every L2 variant. `Gait` is the wheeled-mode
   exception: supported on the wheeled base L2-W (`DeviceType::L2`) and the L2-W Ultra
   (`L2_ULTRA`), rejected on the point-foot L2F — so profile checks gate it by `DeviceType`, not
   by banning it wholesale. Every stop path sends an explicit zero velocity — the doc requires it
   even when the application loop also stops.
4. **Sensor data.** The base L2-W sensor fit is now doc-backed: a stereo camera, one IMU and a
   front fill light, with no 3D LiDAR, no GPS/RTK, no surround fisheye, no microphone/speaker and
   no hard e-stop (all Ultra-only). What remains unknown is how the base camera is exposed: the
   published topic table is explicitly for the Ultra and lists
   `/front_stereo_camera/left/nv12`, `/front_stereo_camera/left/rgb`,
   `/front_stereo_camera/nv12`, `/front_stereo_camera/left/compressed`,
   `/front_stereo_camera/compressed`, `/surround_camera/{front,rear,left,right}/compressed` and
   `/surround_camera/stitched/nv12`, but not the base topic, format, rate or transport (SDK pull
   vs. on-robot graph). Do not copy the Ultra rows onto the base profile. Use whichever forward
   camera the delivered unit actually exposes for `terrain_recognizer`; until that is measured,
   `dino_v3` stays `unconfigured` rather than inventing an input source. `SetImuConfig` (0–100 Hz),
   `SetLuxConfig`, `SetMcConfig`, `SetSpeedReportConfig` (1–50 Hz) and `SetJointStateConfig`
   select the rest; joint arrays must be matched by `names`, not by a fixed index.
5. **Simulation and test validation.** No URDF, mesh or simulation package is documented, so the
   mesh simulator first needs an L2-W kinematic profile and sensor extrinsics from the delivered
   unit's calibration — until then no sim result counts. Acceptance gate, in order: existing
   probes return identical verdicts when no L2-W profile is selected; on the robot, stand/walk and
   velocity tracking with explicit stop; `Odometry`/TF drift against MindSLAM; camera streaming
   with correct stamps; stair posture entry and exit; software e-stop; control-loss handover.
   Failures are recorded against the gate, not papered over with a changed fixture.

### 3.1 Terrain recognizer

1. **ROS 2 parity.** The node is ROS 1 today because the reference backend consumes
   `/odin1/cloud_slam` directly. A ROS 2 port needs the same factory surface (the header is
   ROS-agnostic apart from `ros::NodeHandle` in `configure()`), and then a `terrain_recognizer`
   entry in `bringup.launch.py`.
2. **Consumer wiring.** `mission_manager` and `floor_manager` do not subscribe yet. The first
   consumer should be a *soft* gate — annotate the active path segment, do not block it — so a
   misclassification cannot strand the robot. `TerrainScene` is the message for this: it already
   carries every simultaneous terrain with its region, which is exactly what "take this stair
   flight, avoid that ramp" needs.
3. **Per-instance parameters.** Backend parameters are node-global today (`min_steps`, ROI
   thresholds), so multi-instance sites differ by region only. Move them to a per-instance
   namespace (`~instances/<name>/params`) so two stair instances can use different `min_steps`.
4. **DINOv3 prototype.** Fill in `dino_v3_backend.cpp` (walkthrough: [04 · Add a Custom Terrain
   Recognizer](usage/04_custom_terrain_backend.md)): subscribe `image_topic`, crop with
   `input_size`, classify into the fixed `type` vocabulary, and scale the logits into
   `confidence`. Acceptance gate: publish `valid=false` rather than guess whenever the model is
   unavailable, exactly like the stub does today. For several regions, run **one** forward pass and
   emit per-ROI crops rather than one pass per instance — instances multiply CPU, and the
   compute-board budget in the platform SPEC does not survive N inferences.

   **Runtime decision (2026-12-07).** Use **ONNX Runtime C++** with ONNX as the model artifact
   contract. The CPU execution provider is the x86 parity/test path; on the Jetson use the CUDA or
   TensorRT execution provider only when `GetAvailableProviders()` confirms it, with CPU fallback.
   Torch C++ is a fallback only if ONNX export cannot represent the model without custom
   operators; OpenCV DNN is rejected for the ViT because its operator coverage and Jetson backend
   support are the weakest of the three. Keep ONNX Runtime optional
   (`find_package(onnxruntime QUIET)` plus a compile guard): a host without it still builds the
   node, and `dino_v3` keeps the stub's `valid=false` behaviour. The camera subscription itself
   still needs `cv_bridge` / `image_transport`; that is independent of the runtime choice.

   **Implementation gates (all three before a real model lands).** (1) *Model artifact*: an exported
   DINOv3 ONNX with a recorded checksum, opset, input shape and output vocabulary; `model_path`
   must point at it, and a missing or unreadable file stays `valid=false`. (2) *Export parity*:
   export `[N,3,518,518]` (N = ROI batch), run it through ONNX Runtime CPU on the development
   host, and match the Python reference logits/embeddings within a stated tolerance. Preprocessing
   must be identical, and multiple ROIs go through one batched `Run()`, never one inference per
   instance. (3) *Jetson benchmark*: pin the ONNX Runtime build to JetPack's CUDA / cuDNN /
   TensorRT, verify the execution providers, and measure p50/p95 latency, memory and thermals at
   the target rate. FP16 is the first target; INT8 only after a calibrated accuracy check. If the
   budget is missed, lower this backend's rate, distil to a smaller input/model, or move inference
   to the edge host behind a hard timeout — never publish a guess. `observe()` keeps a
   latest-frame worker; a late or failed inference returns the cached verdict with `valid=false`.

5. **Learned-backend guardrails.** A learned backend must keep the same `type` vocabulary, always
   publish `geometry` (the region it judged), and must never publish `stair_up` / `stair_down`
   with `confidence` below the configured threshold — the escape slot suppresses itself on those
   verdicts, so a false positive strands the robot at the foot of the stairs.

### 3.2 Escape policy

1. **`dino_escape` / learned policies.** The registry already accepts a dotted module exposing
   `create_policy(cfg)`, so a policy can live outside this repo. Such a policy must pass the same
   acceptance suite as the reference one (`NeuPAN/example/sw01_bench/test_escape_policy_slot.py`),
   including the node attribute surface that `neupan_ros.py` reads directly.
2. **Per-robot `config` files.** `robots/<robot>/neupan/escape_policy.yaml` now carries the
   local-maneuver parameters, selected by `local_planner.escape_policy.config` and overlaid on
   the legacy `stuck_escape:` block. The block stays the non-profile fallback and still owns
   `route_rotation:` for `mission_manager` and the simulator. Its policy keys cannot be removed
   until every launch path — including the benchmark — loads the file, because the policy
   defaults differ from the shipped values (`trigger_frames` 15 vs 10, `rotate_speed` 0.8 vs
   0.5, `duration_sec` 1.5 vs 2.4).
3. **Trace parity.** Any replacement must keep publishing `escape_active`, `escape_count` and
   `escape_direction` on `/neupan/control_trace`, and keep `active`, `count` and
   `escape_direction` on `/neupan/escape_trace`. `/neupan/replan` is a `std_msgs/Empty` trigger
   that `mission_manager` listens to, so it carries no fields; the operator console records the
   trace topics rather than parsing them.

### 3.3 Simulation platform — integrate ManifoldTech MT-Real2Sim-Tutorial (Isaac Sim 5.1)

ManifoldTech's [MT-Real2Sim-Tutorial](https://github.com/ManifoldTechLtd/MT-Real2Sim-Tutorial)
(Isaac Navigation Sim; upstream `master` is the released stack, `v2` is active development; read
2026-12-16) is an Isaac Sim 5.1 ↔ ROS 1 Noetic / ROS 2 unified navigation framework with a
Real2Sim pipeline: Q9000 scan → MindCloudX export (`cloud.pcd`, `3dgs.ply`, `mesh.ply`) → offline
USDZ scene and 2D PGM/YAML map → Isaac Sim. Its `sim_bridge` / `sim_bridge_ros2` packages speak
the same `/odin1/*`, `/clock`, TF and `/cmd_vel` contract as the real Odin1 driver, and it
supports kinematic_car, Spot, Go2 and RoboMaster; upstream `integrations/ons2/` ships demo maps,
waypoints and smoke tooling and reports two ROS 2 Go2 missions completed in November 2026.
**Status (2026-12-16): design only — not integrated; this tree only links the external tutorial
in `README.md`, has no Go2 simulation profile (`robots/go2_sim` is absent) or
`docs/simulation/04_simulation.md`, and `MT-Real2Sim-Tutorial/` and
`ros2_ws/src/sim_bridge_ros2/` are gitignored.**

1. **External pinned dependency, opt-in simulator profile.** Do not vendor the tutorial repo,
   Isaac Sim image, USDZ scenes or the ROS bridge. Pin an upstream commit (never track `v2`
   blindly) and keep the simulator on the GPU workstation that meets the upstream requirements
   (Ubuntu 22.04/24.04, NVIDIA RTX 3070+ with ≥ 8 GB VRAM, driver ≥ 560, Docker +
   nvidia-container-toolkit, Isaac Sim 5.1 image). Add an opt-in `robots/go2_sim` profile and
   its launch/bridge wiring without changing any existing robot profile, default launch or probe;
   the robot compute board never runs Isaac Sim or the Real2Sim conversion.
2. **One ROS contract, no sim branches in navigation.** `sim_bridge_ros2` (and `sim_bridge` on
   ROS 1) is the only seam. It publishes `/odin1/odometry` (`odom → imu`),
   `/odin1/cloud_slam` (`map` frame), `/odin1/image/compressed`, `/odin1/imu`, `/clock` and,
   when the scene enables depth, `/odin1/depth` + `/odin1/depth/camera_info`; it subscribes to
   `/cmd_vel` as the sole control input and `/sim_reset`. The `odin` TF layout is
   `map → odom → imu`, with `map → odom` published as identity **for simulation only** — it
   must never be selected by a real-robot profile, where MindSLAM owns `map`. Navigation nodes
   run with `use_sim_time:=true`; a stalled `/clock` or dropped bridge must drive `/cmd_vel` to
   zero through the existing watchdog instead of holding a stale command.
3. **Real2Sim assets stay offline and provenance-checked.** The pipeline Q9000 scan → MindCloudX
   training/export → `export_usdz.py` (collision mesh simplification, distance cut, keep the
   mesh hidden and `collision_approx=none`) → USDZ + PGM/YAML map + spawn/floor metadata is
   offline. Large scenes, maps and the separately distributed RoboMaster scan stay outside git;
   code is Apache-2.0 while scanned/reconstructed assets are CC BY-NC-SA 4.0, so any
   redistribution needs license review and SHA-256 records. Demo map conventions (unknown cells
   filled free, wall/door blocked, ≥ 1.1 m waypoint clearance) are per-scene calibration, not a
   universal rule; never fetch assets at runtime.
4. **Simulation evidence is supplementary, never a hardware verdict.** Isaac Sim is GPU
   physics/rendering: its rate and sensors do not validate real-time control, noise, hardware
   safety or Jetson performance, and no sim run counts as a robot test. The deterministic mesh
   simulator (`multifloor/sim`, its probes, `test_recognizers.js` and the escape fixture) stays
   the fast regression gate; Isaac runs add end-to-end mission replay and Real2Sim scene
   fidelity. Stop/e-stop/control-loss gating remains ONS2's; gait actuation stays off by default.
5. **Acceptance gate.** In order: every existing profile, launch and probe is unchanged when
   the simulator is absent; bring up one Go2 + ROS 2 Jazzy run on `office_0923_sim` (upstream
   verified configuration) and prove `/clock`, `/odin1/*`, TF and `/cmd_vel` with
   `use_sim_time:=true`; replay the preset 3- and 5-waypoint missions and record topic/TF/clock
   evidence; then one full Q9000 → USDZ/PGM/meta → ONS2 map round-trip on a non-demo scene
   checking map alignment, no floor/wall clipping and repeatable routes; claim ROS 1 parity only
   after a ROS 1 `sim_bridge` run. Failures are recorded against the gate, not smoothed over by
   changing fixtures. Until then §3.3 stays design-only/unverified.

### 3.4 Simulation assets — import NVIDIA SimReady Central

1. **Offline conversion, not a runtime loader.** [sim/](multifloor/sim/README.md) accepts
   `.obj`/`.stl` through the file picker (unit and up-axis are user-selectable) and `build.py`
   inlines the demo meshes, so the built page stays self-contained. SimReady Central ships
   USD/USDZ — PBR materials, colliders and rigid-body physics that neither the picker nor three.js
   can read. The converter therefore runs offline and emits glTF/OBJ plus a per-asset sidecar
   (units, up-axis, collider boxes, material class). Nothing may be fetched at page load, so large
   assets ship as a scene bundle beside `mesh_scene_data.json` rather than being inlined.
2. **Render world ≠ nav world.** The planner consumes `buildMap`'s walkable/surfaceCell
   predicates, the obstacle cylinders and the stair tread/landing stamps — not artist geometry.
   Every imported asset needs a mapping onto that vocabulary (a rack is an obstacle volume that may
   stand on walkable floor; a gate is a restricted-area boundary; a stair flight needs tread stamps
   and landing ties). Assets with no mapping land in a display-only props layer.
3. **Scope limit.** SimReady is strong on industrial props and weak on nav-critical terrain, so
   `make_example_*.py` stays the authoring path for stairs/ramps/floors and SimReady contributes the
   clutter layer that makes the escape policy and the simulated sensors realistic. An asset
   qualifies only if `multifloor/sim/test_recognizers.js` reaches the same verdict on it as on the
   hand-built fixture.
4. **Acceptance gate.** Importing props must not move a planning decision: `probe_plan.js`,
   `probe_sweep.js` and the Chrome probes under `multifloor/sim/.probe/` must return identical
   paths for the shipped demos with and without the asset layer, and a failed conversion must fail
   the build loudly — the same rule as `build.py`'s unknown `route_rotation` keys, because a
   silently skipped asset is indistinguishable from "the planner avoided it".

### 3.5 Feedforward 3DGS prior for the local planner and the escape

1. **Precomputed, never rasterised on the robot.** "Feedforward" means the splat map is built
   offline and consumed at runtime as a point-and-label prior — no per-frame Gaussian rasterisation
   on the compute board, which has no budget for it (the same reasoning that caps the DINOv3
   prototype at one forward pass). `scripts/map_processing/ply_to_pcd.py` is the reference
   converter: it drops low-opacity floaters and oversized Gaussians and writes PCD, which is the
   shape the local layer wants anyway.
2. **The blind spots it covers.** Three failures the reactive stream cannot fix today: glass,
   mirrors and dark surfaces return sparse LiDAR, so NRMP believes the space is free; geometry above
   the sensor band is invisible (a stand on a tread cannot see the flight it is on — the sensor tops
   out at +0.30); and the escape's corridor verdict (`in_corridor_now`, `corridor_half_width`, the
   bounded-rotation cap) reads only live points, so one person occluding a wall flips it and either
   disarms or over-fires the escape.
3. **Same contract as the live point set.** The prior enters in the map frame with the same
   filtering and a per-point `source` tag. The escape and `adaptive_d_max` measure in metres and
   reduce with low percentiles precisely so a stray point cannot decide `d_max` or a rotation cap;
   unfiltered splat noise reintroduces exactly that failure and gets no exemption from the filter.
4. **The prior may shape, never trigger.** Only live points may latch a stall count or a blocked
   verdict; the prior contributes clearance, side walls and above-band geometry. A stale splat of a
   pallet that has since moved must never be able to command a reversal, and prior points must die
   when a live free-space ray passes through them — the take-back discipline the occupancy layer
   learned when a scan write-back silently erased the inflation ring one cell at a time because the
   two were not rebuilt together.
5. **Slot and acceptance gate.** Select it with `local_planner.prior.backend` through the existing
   `robot.yaml` → launch arg → env chain, next to `terrain_recognizer.backend` and
   `escape_policy.backend`; absent configuration behaves exactly as today. Prove it in the mesh
   simulator first (prior plays the map layer, live data the `state.obs` layer), then on the robot:
   a glass-wall replay where live-only planning enters the glass and the prior-assisted run routes
   around it, and a moved-obstacle replay where the prior alone must not fire an escape.
   `test_escape_policy_slot.py` must pass unchanged.

### 3.6 World-model 3D navigation (Amap ABot-class)

Amap's ABot stacks a **navigable world model** on an interactive world: a data layer
(`ABot-3DGS`, a digital-twin factory that turns scanned space into a programmable environment;
`ABot-PhysWorld`, which keeps generated data physically consistent), a navigation foundation model
(`ABot-N`: cross-scene indoor/outdoor route planning and spatial understanding), a manipulation
foundation (`ABot-M`), and a predict → act → compare → self-correct loop. ONS2 has the data layer
and no learned model layer: 3D navigation today is *geometric* end to end (`map_planner`'s inflated
A\* over `sliding_map`, the `octo_planner_ros1` 3D variant behind the same `PlanPath` contract, the
tread/landing stamps the recognizers write). The target is the traversal *affordance* a world model
adds on top — what a cluttered, signless or never-before-seen space permits — not a wholesale swap
of the planner.

1. **Additive proposal layer, not a new planner.** The model may *rank or propose* routes and
   affordance regions; the deterministic chain keeps authorship. A proposal enters as an extra
   via-point / waypoint preference handed to the existing `PlanPath` contract, so the same
   `validatePath()` gate, install gate and `escape_route_gate.h` acceptance rules screen it as if
   `mission_manager` had generated it. A hallucinated route must be *uninstallable*, not merely
   unlikely — the same authority split as §3.5 rule 4 (shape, never trigger), and what lets the
   feature stay opt-in under the default-unchanged rule.
2. **Enter through the existing slots, one per surface.** Terrain semantics go through a learned
   `terrain_recognizer` instance (new backend in the factory, publishing `TerrainObservation` /
   `TerrainScene` in the fixed `type` vocabulary); local recovery through
   `local_planner.escape_policy.backend` (the registry already takes a dotted module exposing
   `create_policy(cfg)`); route affordance needs one new slot only —
   `global_planner.affordance.backend`, wired through the same `robot.yaml` → launch arg → runtime
   env chain as the other two.
3. **`ABot-3DGS` and §3.5 are the same asset.** The world model's data layer consumes 3D Gaussian
   scenes; §3.5 already converts splats to PCD (`scripts/map_processing/ply_to_pcd.py`) and feeds
   them to the local layer, and [sim/](multifloor/sim/README.md) is a miniature digital-twin
   factory: `make_example_*.py` authored terrain, the SimReady prop import of §3.4, and
   probe-verifiable planning decisions. Build the training/evaluation corpus on that pipeline rather
   than a parallel one, so a scene is usable as sim regression fixture and as model data without
   re-export.
4. **Inference stays off the authority path.** A VLA-scale model does not run on the dog's compute
   board — the SPEC's board budget is the same constraint that caps the DINOv3 prototype at one
   forward pass (§3.1.4). Either distil down to that budget or run it on the edge host already used
   for the VLM terminal, behind a hard timeout, with the robot navigating normally when it is
   unreachable, late or absent. Every learned surface keeps the abstain contract: `valid=false` /
   no opinion, never a guess (the §3.1.5 guardrails — a false `stair_up` verdict suppresses the
   escape and strands the robot at the foot of a real staircase).
5. **Acceptance gate.** Prove it in the mesh simulator first — an ABot-class affordance proposal
   scored against the shipped demos' A\* baselines, where "better" must mean shorter or wider
   *and* still passing `test_recognizers.js` — then on the robot with two replays: an unseen
   cluttered corridor the geometric cost model has no vocabulary for, and a cross-floor handover.
   Non-regression is explicit: `probe_plan.js`, `probe_sweep.js`, `probe_nogo.py`,
   `probe_autonogo.py`, `probe_escape_contract.js` and `test_escape_route_gate.cpp` (all under
   `multifloor/sim/.probe/` except the C++ test) must return identical verdicts with the new slot
   unconfigured.
6. **Closed loop last.** The predict → act → residual-feedback self-correction that defines the
   ABot stack is the piece ONS2 is least ready for: it needs per-transition records that survive a
   restart, and localization stays Odin1 MindSLAM's, so any predicted-vs-actual comparison must be
   made in the `map` frame against a pose source that does not know the model exists. Log the
   residuals early (the `/neupan/mission_escape_trace` shape is the precedent), but keep
   self-correction out of scope until there is a stored corpus to correct against.

### 3.7 Fuse LingBot-Navi for global planning and local dynamic planning

[LingBot-Navi](https://github.com/Robbyant/lingbot-navi) combines reusable 3D spatial memory,
object grounding and image localization with a vision-language backbone and a trajectory decoder
for coordinate navigation. Its reference local planner follows the predicted route from the current
rendered view and pose. ONS2 should integrate it as **two adapters behind the existing planner
slots**, not treat the upstream demo as a drop-in ROS planner: the published 3DGS execution example
uses kinematic updates without collision physics, so dynamic-obstacle safety must come from live
inputs and ONS2's deterministic gates.

1. **Global adapter behind `PlanPath`.** Add an opt-in `global_planner.backend: lingbot_navi`
   adapter advertising the existing `nav_interfaces/srv/PlanPath` contract. Translate the ONS2
   start, goal, active floor frame and spatial memory into a route request, then return a map-frame
   `nav_msgs/Path`. No route, low confidence and timeout are failures, never invented waypoints.
   The route must still pass `validatePath()` and the `mission_manager` install gate; the model
   cannot inject a path around them.
2. **Local adapter for dynamic execution.** Select `local_planner.backend: lingbot_navi` with
   `interface.mode: action`, preserving the existing `nav_path` action, `stop_topic` and `cmd_vel`
   contract. Replace the upstream 3DGS renderer with time-synchronized live camera/depth or
   projected LiDAR plus MindSLAM/TF pose, and convert each predicted turn/forward action into a
   bounded `geometry_msgs/Twist`. Live point-cloud clearance, footprint constraints and velocity /
   acceleration limits remain authoritative. A stop, preempt or invalid observation must zero
   `/cmd_vel`; fallback to NeuPAN requires an explicit handover so the single-publisher invariant
   is never broken.
3. **Spatial memory is a prior, not a pose authority.** Build LingBot-Map memory from the same
   scene corpus and assets used by §3.4 and §3.5, retaining the source splats where the model needs
   them and deriving ONS2 geometry from that same source. MindSLAM remains the localization and
   floor owner. LingBot-Navi's image-localization estimate may condition a route request only when
   it agrees with the current MindSLAM/TF pose within a configured bound; disagreement, a map
   change or stale memory must produce an abstention rather than a relocalization jump.
4. **Keep GPU inference off the control path.** The upstream release requires Linux x86_64, Python
   3.10+, an NVIDIA GPU and CUDA 12.8, and reports evaluation on H20-3E hardware. Run the model on
   the edge host behind the ROS adapter with hard request deadlines, sequence numbers and
   stale-frame rejection; the robot-side adapter must never block a control callback on inference.
   An unreachable or late host degrades to a failed global request or a controlled local stop and
   deterministic fallback. Keep the upstream code, weights and dataset as an optional external
   dependency until their licenses are reviewed.
5. **Acceptance gate.** First reproduce the upstream static SR/SPL baseline, then test in the mesh
   simulator with moving obstacles, occlusion, stairs/ramps and restricted/no-go areas against the
   shipped `map_planner` + NeuPAN baseline. Compare success rate, SPL, minimum clearance, safety
   interventions and end-to-end latency. Finish with low-speed ROS 1 and ROS 2 replays covering
   sensor dropout, delayed inference, stale memory and a moving obstacle; all existing probes and
   contract tests must remain unchanged when the backends are not selected.

### 3.8 Cloud map library — georeferenced outdoor/indoor maps, radius fetch and reverse updates

A cloud map library should index outdoor and indoor maps in one catalog, anchored to geographic
coordinates (WGS84 ↔ local ENU ↔ map frame), so a robot can load the outdoor and indoor maps for
a user-supplied scene address/POI, or — when map information is missing or localization degrades —
infer where it is from remaining evidence and dynamically fetch the outdoor and indoor maps within
a configurable radius (example 500 m, a game-like dynamic view of valid maps). Real-time scans can
also be compared against the stored historical map and proposed back as incremental cloud updates,
behind confidence, review, conflict and rollback rules. Source: user proposal **2026-12-19**.
**Status (2026-12-19): design only — not started; no cloud service, catalog, georeference schema,
radius query, cache or reverse-update pipeline exists in this tree.**

**Existing pieces to reuse vs. missing pieces (checked 2026-12-19).** Reusable today: the local
map loader path (`--map=<name>` in `scripts/ons2_*.sh`; `<name>.yaml`/`.pgm` under
`ros_ws|ros2_ws/src/map_planner/maps/` and `<name>.bin` under `customer_file/`);
`ons2_prepare_odin_reloc_config` in `scripts/lib/ons2_lib.sh` (writes `custom_map_mode: 2` and
`relocalization_map_abs_path`); `ros_ws/scripts/odin_load_map.py` (ROS 1 driver
`device_mode`/`load_map`/`reset_initial_pose` services); local map listing/start in
`web_console`; ROS 1 `floor_manager` with `robots/go2/floors.yaml` (`SwitchFloor` /
`arrived_at_floor`, pause mission, zero velocity, swap map + `.bin`, restart the Odin driver,
wait for stable TF, clear `sliding_map`); and map production by `pcd_to_pgm.py`,
`pointcloud_saver`, `pcd2pgm`, MindCloud Studio and the §3.3 Real2Sim Q9000 → USDZ/PGM pipeline.
Limits of those pieces: floor/map entries are local files with per-floor map origins and no
geographic anchor; `floor_manager` is ROS 1 only and MindSLAM cannot hot-switch maps, so a switch
is a stop → rewrite → restart → relocalize cycle; none of the map tools emits WGS84 anchors,
versions or uploads. RTK is advertised in the README (Odin RTK Fusion) and `.gitmodules` pins
the optional `odin_rtk_fusion` submodule (Odin-RTK), but in this checkout that submodule is
uninitialized/empty and `scripts/odinRTK/README.md` is a placeholder — there is no RTK
ingestion/quality/fusion code or ROS slot in-tree, and the base L2-W has no GPS/RTK. Missing
entirely: cloud catalog/API/auth, geospatial/venue/floor index, WGS84↔ENU transforms, radius
query and prefetch, cache/eviction policy, scan-vs-map change detection, review/version
publication/rollback and privacy controls.

1. **Unified catalog and immutable map packages.** Index outdoor maps and indoor maps
   (building/floor/venue) under stable map IDs with aliases, scene address/POI metadata, coverage
   polygon/floor bounds, and an explicit geodetic anchor: WGS84 origin (lat/lon and ellipsoidal vs.
   geoid height convention), ENU yaw, WGS84 ↔ ECEF ↔ ENU ↔ map-frame transforms, and surveyed
   control points/residuals. Every indoor map also carries a building anchor plus its per-floor
   local transform; existing independent floor origins must be mapped explicitly rather than
   assumed shared. Each package lists its artifacts (`<map>.yaml/.pgm`, MindSLAM `.bin`, optional
   PCD/3DGS/USDZ assets from §3.3–§3.5), sizes, checksums, resolution, frame names, compatible
   driver/ONS2 schema, version/parent, provenance (scanner/robot, license, site owner),
   `observed_at`/freshness, confidence and lifecycle state (draft/published/deprecated/recalled).
   The catalog is an external service with read and controlled write APIs, authenticated per
   site/robot; it is never on the robot control path, and manifests/packages are verified
   (checksum and signature) before stowage or activation. Gate: schema validation rejects missing
   anchors, frame mismatches and bad checksums; anchor round-trip against surveyed points stays
   within the site-configured tolerance; the catalog works offline for packaged tests; existing
   local `--map` loading is unchanged when the feature is off.

2. **Explicit load and radius-based dynamic view.** Explicit path: a user supplies an address, POI,
   scene or map ID; the service resolves the containing outdoor map plus the building/floor indoor
   maps, downloads manifests/artifacts into a bounded local cache, verifies them, and activates
   only while parked/stationary through the existing stop → swap → relocalize handshake
   (`floor_manager` is the ROS 1 reference). Ambiguous addresses must present candidates or ask
   the operator, never silently guess. Implicit path when map information is lost or localization
   is degraded: infer candidate scene/position/floor from the last known georeferenced pose, RTK
   solution quality, Wi-Fi/BLE/UWB fingerprints, camera place recognition and IMU/motion history,
   with confidence bounds; query and fetch the union of outdoor maps and indoor maps intersecting
   a configurable radius around that estimate (500 m is a starting example, adjustable by site
   and robot; the radius is the map view that is valid for the current situation). Rank by
   likelihood/distance, containing venue/floors and planned route/next floor; prefetch in the
   background along the route; enforce expiry/staleness, bandwidth/battery/network budgets and a
   vehicle-side storage quota with LRU plus pinned active/mission maps. Network or cloud loss
   falls back to cached maps with a visible stale marker; low-confidence inference or multiple
   incompatible candidates must abstain and ask rather than pull a guessed map. Gate: explicit
   address/ID loads the expected outdoor + indoor set; a simulated lost-map scenario resolves the
   correct radius set within quotas; interrupted downloads or cache eviction never corrupt or
   remove the active map; no map activation occurs while moving; ambiguous cases abstain.

3. **Outdoor RTK relocalization, indoor geographic anchors and transitions.** Outdoor maps are
   navigated in a georeferenced frame: fuse Odin SLAM odometry with RTK/GNSS GGA (for example the
   Odin RTK Fusion path pinned in `.gitmodules`, or an equivalent external RTK input) and gate on
   solution quality — fixed, float/single, and RTK-lost states must be distinct. Carry solution
   covariance into pose uncertainty: fixed supports normal outdoor navigation; float/single is a
   degraded mode with widened uncertainty and reduced speed/operating envelope; RTK loss falls
   back to MindSLAM local relocalization/dead reckoning with growing uncertainty, never claiming a
   fixed global fix. Stop or abstain when uncertainty exceeds the configured bound or the scan
   disagrees with the map. Indoor localization stays MindSLAM `.bin` relocalization in the
   building/floor map frame, with the map's geographic anchor used for catalog lookup and
   outdoor↔indoor alignment, not as a claim that GNSS works indoors. Entrances/doors/ramps are
   transition points with shared control points: pause/zero velocity, verify both localization
   hypotheses agree within bound, then switch map and restart relocalization (MindSLAM cannot
   hot-switch); disagreement keeps the robot on the current map or stopped. Exactly one pose/frame
   authority may publish at a time. Gate: RTK fixed/float/lost and delayed-fix replays show the
   required degradation and warnings; outdoor anchor and indoor anchor round-trip checks pass;
   transition switch works only when stable and aligned; platforms without RTK (including base
   L2-W) keep the feature disabled or explicitly report unsupported, not degraded silently.

4. **Reverse update: change detection, review and rollback.** During navigation, compare live
   scans/point clouds (`/odin1/cloud_slam`, scans, keyframes or equivalent) projected with a
   validated pose against the historical map and §3.5 prior/scene assets. Detect additions,
   changes and removals, but reject transient geometry by requiring temporal persistence across
   frames/visits and filtering moving people/vehicles, shadows, dust and pose drift; a single
   scan can never rewrite the map. Produce a delta scoped to the exact base map version with
   evidence hashes/frames, pose/RTK/relocalization confidence, site/map ID and provenance. Upload
   only under an explicit site/operator policy (for example charging/Wi-Fi/consent), encrypted
   and authenticated; uploading raw camera imagery is off by default. The cloud checks the base
   version, rejects or merges concurrent edits on disjoint regions, quarantines conflicts and
   suspicious/structural/floor/large changes for human review, and publishes a new immutable
   version atomically only after the review policy passes (low-risk high-confidence classes may
   auto-publish only when explicitly configured). Keep an audit log and one-step rollback;
   robots consume published versions only and never self-approve their own upload. Privacy and
   access control cover site/robot authorization, retention/deletion, PII minimisation, encrypted
   storage and signed manifests. Gate: offline replay with planted added/changed/removed objects
   and moving objects accepts persistent changes and rejects movers/low-confidence deltas; stale
   base/conflict upload is rejected or quarantined; rollback restores the prior version; disabled
   mode uploads nothing and leaves navigation/probes unchanged.

5. **Phased delivery, safety boundaries and scheduling priority.** Deliver in phases with gates:
   **Phase A** catalog/package schema, georeference transforms and offline validation plus local
   cache skeleton (no network required) — gate as in rule 1; **Phase B** explicit address/scene
   load, checksum verification and stationary atomic activation — gate as in rule 2 explicit path;
   **Phase C** radius-based inference/prefetch/expiry and lost-map abstention — gate as in rule 2
   implicit path; **Phase D** outdoor RTK fixed/float/lost handling, indoor anchors and
   outdoor↔indoor transitions, reusing §3.3/§3.4 map artifacts — gate as in rule 3; **Phase E**
   scan-vs-map diff, review/conflict/rollback and privacy controls — gate as in rule 4. Across all
   phases: a stale or unverified map is flagged, never silently treated as truth; cloud/network
   failure degrades to cached/offline behaviour; checksum/auth/schema failure rejects the package;
   ambiguity stops/asks; map switches require a stationary robot and stable relocalization; no
   cloud call blocks control; the existing `--map`, `floor_manager` and probe paths stay
   unchanged by default. This track is normal priority at §3.8 (no new §3 priority exception):
   it depends on §3.3 Real2Sim/asset tooling for scene packages and complements §3.4–§3.7 map/prior
   consumers, and reuses the local map loader and `floor_manager` handshake rather than replacing
   them. For future automatic scheduling, keep it behind §3.0 L2-W and the §3.3 exception and
   after the existing §3.1–§3.7 work; Phase A is the first self-contained increment once approved.

---

## 4. Compatibility rules (do not regress these)

- **Default unchanged.** Absent configuration keeps `stuck_escape` and launches no terrain node.
- **Message superset.** `TerrainObservation` carries everything the legacy `/stair_gait/status`
  JSON exposes — `state`, `steps`, `rise`, `span` map to `legacy_state`, `steps`, `rise_m`,
  `span_m` — plus `confidence`, `geometry`, `backend` and `instance`, and the node republishes the
  legacy JSON (`state`, `steps`, `rise`, `span`). Disable the republish (`publish_legacy: false`)
  only when the legacy actuation node still owns the topic; two publishers on one topic is a bug,
  not a feature.
- **One legacy verdict.** However many instances run, `/stair_gait/status` stays a single reduced
  verdict, and only instances overlapping the forward corridor may vote. Anything else lets a
  side-facing region suppress the escape while the robot walks into a staircase.
- **Same tests.** A new escape policy is accepted only if it passes the reference suite; a new
  terrain backend is accepted only if it degrades to `valid=false` on missing input instead of
  emitting a guess.
- **New body, no new default.** The L2 bridge is opt-in through a new robot profile; every
  existing profile, launch file and probe keeps its current behaviour, and no default launch may
  require the vendor SDK.
