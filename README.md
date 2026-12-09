# rcs_linux

Real-time Linux C++20 robot control lower layer (migrated from TwinCAT 3 C++ `RCS_LOW`), mirroring the upper-layer `tbm_robot_control` site-package architecture for high code reuse and zero-recompilation YAML configuration.

## Architecture

### Reusable Site-Agnostic Core Libraries (compile once, reuse everywhere)
- **`core/`**: RT primitives (`SpscQueue`, `SeqLock`, `GradedWatchdog`, `SafetyGuard`, `RtClock`, `RtThread`, `ErrorCode`, YAML helpers, `watchdog_config`).
- **`hardware/`**: Pure POD `DriveInput`/`DriveOutput`, CiA 402 state machine (`Ds402Axis`), `SimMaster`, IgH EtherCAT `IghMaster`, `ethercat_config`.
- **`communication/`**: 3-channel ZeroMQ + Protobuf v3 gateway (`RcsServer`), PlotJuggler UDP telemetry publisher, `comm_config`.
- **`modules/`**:
  - `modules/arm/`: `ArmDrive`, `ArmMotion`, `ArmController` (with direct `[RT]` motion & feedforward APIs), explicit `ArmApi`, `arm_config`.
  - `modules/gripper/`: `GripperDrive`, `GripperController`, explicit `GripperApi`, `gripper_config`.
  - `modules/sensor/`: `SensorHub` (6-axis FT + 8-channel UL).
  - `modules/runtime/`: `RobotRuntime` (1 ms RT loop + 1 kHz `[RT]` user callback) and `site_config` loader.
- **`rcs_server/`**: Single reusable server entry (`rcs_server/main.cpp`) shared across all site targets.

### Site-Specific Packages (mirrors `tbm_robot_control`)
- **`arm_laboratory/`** (`run_options.yaml` + `config/` + `examples/`):
  - `run_options.yaml`: top-level mode selector (`active_mode: hw_2axis | sim_2axis | hw_7axis | sim_7axis`) beside `config/`.
  - `config/`: hardware/module YAMLs (`arm.yaml`, `arm_2axis.yaml`, `ethercat.yaml`, `ethercat_2axis.yaml`, `gripper.yaml`, `endpoints.yaml`, `watchdog.yaml`).
  - CLion targets: **`lab_rcs_server`**, **`lab_01_read_state`**, **`lab_02_ptp_motion`**, **`lab_03_override_ruckig`**, **`lab_04_streaming_rt`**, **`lab_05_offline_trajectory`**, **`lab_06_ring_buffer`**.
- **`arm_chengjian/`** (`run_options.yaml` + `config/` + `examples/`):
  - `run_options.yaml`: top-level mode selector (`active_mode: hw_7axis | sim_7axis`) beside `config/`.
  - `config/`: hardware/module YAMLs (`arm.yaml`, `ethercat.yaml`, `gripper.yaml`, `endpoints.yaml`, `watchdog.yaml`).
  - CLion targets: **`chengjian_rcs_server`**, **`chengjian_01_read_state`**, **`chengjian_02_ptp_motion`**.

## One-Click Run in CLion (Zero Recompilation on Config Changes)

1. Edit `site.active_mode` in `arm_laboratory/run_options.yaml` (`hw_2axis` / `sim_2axis` / `hw_7axis` / `sim_7axis`) or `arm_chengjian/run_options.yaml` (`hw_7axis` / `sim_7axis`), or tune parameters in `<site>/config/*.yaml`.
2. In CLion's Run dropdown, pick **`lab_rcs_server`** (or **`lab_02_ptp_motion`**, **`chengjian_rcs_server`**, etc.) and click **Run** — no CLI flags, no mode selection in C++ code, and **zero C++ recompilation**.
