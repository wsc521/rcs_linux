# rcs_linux

Linux C++20 real-time robot control lower layer migrated from TwinCAT (`RCS_LOW`), decoupled from physical hardware behind pure POD `DriveInput`/`DriveOutput` interfaces and designed to communicate with the Python upper layer (`tbm_robot_control`) via ZeroMQ + Protobuf v3.

## Architecture

- **Core (`src/core/`)**: Lock-free `SpscQueue` / `SeqLock`, `GradedWatchdog`, `SafetyGuard` (`isfinite`, soft limits, slew-rate clamping), strong `ErrorCode`.
- **HAL (`src/hal/`)**: Pure POD `DriveInput`/`DriveOutput`, CiA 402 state machine (`Ds402Axis`), `--sim` virtual backend (`SimMaster`), and Linux IgH EtherCAT backend (`IghMaster`).
- **Modules (`src/modules/`)**: Internal SI units (`m`, `rad`, `rad/s`, `N`, `Nm`, `s`) across `arm`, `sensor` (FT 6-axis + UL 8-channel), `gripper`, `door`, `turntable`, `slideway`, `wrench`, `cutter_magazine`, and `io`.
- **Communication (`src/comm/`, `proto/`)**: 3-channel ZeroMQ + Protobuf v3 gateway (`DEALER/ROUTER` RPC with `request_id`/`Ack` and single-writer `session_id` lease, `PUB/SUB` multipart `[topic, payload]` per-device state topics, `PUSH/PULL` low-latency stream).
- **Configuration (`config/`)**: `endpoints.yaml` (`ipc://` / `tcp://`), `ethercat.yaml` (EEPROM alias / `VendorID + ProductCode` slave binding), `arm.yaml`, and `watchdog.yaml`.

## Build & Test Workflows

### 1. macOS Local Development (`--sim` & Unit Tests)

Compile and test hardware-independent control logic locally on macOS (without IgH EtherCAT):

```bash
# With CMake (>= 3.22) installed (e.g., via Homebrew: brew install cmake):
cmake --preset macos-sim-debug
cmake --build --preset macos-sim-debug
ctest --preset macos-sim-debug
./build/macos-sim-debug/rcs_node --sim --cycles 50
```

### 2. Linux Simulation + ZeroMQ/Protobuf (Target PC or Docker)

```bash
cmake --preset linux-sim-debug
cmake --build --preset linux-sim-debug
ctest --preset linux-sim-debug
```

Or build reproducibly in Docker:

```bash
docker build -f deploy/Dockerfile.ubuntu24 -t rcs_linux:sim .
```

### 3. Production Linux PREEMPT_RT + IgH EtherCAT Target

Build directly on the x86_64 Linux real-time IPC (where `libethercat` / `ecrt.h` is installed):

```bash
cmake --preset linux-rt-release
cmake --build --preset linux-rt-release
ctest --preset linux-rt-release
```
