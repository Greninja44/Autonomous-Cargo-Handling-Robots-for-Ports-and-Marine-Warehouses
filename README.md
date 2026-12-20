# Autonomous Cargo Handling Robots for Ports and Marine Warehouses

An autonomous ground robot for moving cargo around port terminals, dock sheds and marine
warehouses. It maps its surroundings, plans routes between pickup and drop-off points, detects
people and obstacles with on-board vision, and can be driven, monitored and tasked from any
browser on the site network.

Built on **ROS 2 Humble**, with a **FastAPI + React** web dashboard, **Nav2 + SLAM** for
autonomous navigation, **YOLO** object detection, and an **LLM / MCP** layer so the robot can
eventually take high-level instructions like *"move pallet B3 to dock 2"*.

---

## Contents

- [Why](#why)
- [Capabilities](#capabilities)
- [System architecture](#system-architecture)
- [Repository layout](#repository-layout)
- [Hardware](#hardware)
- [Getting started](#getting-started)
- [Running the robot](#running-the-robot)
- [Web dashboard](#web-dashboard)
- [Skills and modes](#skills-and-modes)
- [Custom ROS interfaces](#custom-ros-interfaces)
- [Safety](#safety)
- [Roadmap](#roadmap)
- [Documentation](#documentation)

---

## Why

Ports and marine warehouses spend a lot of labour on short, repetitive moves: containers, pallets
and crates going between quay, staging area, storage racks and loading bays. These sites are also
hard for robots. They are large, they change all the time, and people, forklifts and trucks share
the same space. Floors can be wet, the light changes, and Wi-Fi is often weak.

This project is a working platform for that problem. It covers the navigation, perception,
supervision and task layers an autonomous cargo handler needs, on hardware that's cheap enough to
iterate on.

---

## Capabilities

| Area | Status | What it does |
|---|---|---|
| **Remote supervision** | ✅ Working | Browser dashboard with live telemetry, camera, LiDAR, map and logs |
| **Manual control** | ✅ Working | Joystick, keyboard or gamepad driving, with server-side speed limits, watchdog and e-stop |
| **Mapping (SLAM)** | ✅ Working | Builds an occupancy map of the warehouse floor live |
| **Autonomous exploration** | ✅ Working | Frontier-based exploration that maps unknown areas with no operator |
| **Point-to-point navigation** | ✅ Working | Click a goal on the map or use saved waypoints (dock, rack, staging lane) |
| **Object / person detection** | ✅ Working | YOLO detections drawn live over the camera feed and published as ROS percepts |
| **Skill system** | ✅ Working | Typed `RunSkill` action with mode gating (`goto`, `explore_room`, `look_around`, `stop`, …) |
| **Cargo pick & place** | 🚧 In progress | Lift/fork mechanism, load detection and docking to cargo |
| **AI task layer** | 🚧 Scaffold | LLM decision node and MCP server that turn natural-language orders into skills |
| **Fleet coordination** | 📋 Planned | Several robots sharing one site map and task queue |

---

## System architecture

```
┌──────────────────────────────────────────────────────────────────────────┐
│  OPERATOR BROWSER  (phone / tablet / control-room PC)                    │
│  Dashboard · Manual Control + Camera · Sensors · Navigation ·            │
│  Robot Controls · Logs · Settings                                        │
└───────────────────────────────▲──────────────────────────────────────────┘
                                │ HTTP / WebSocket (JSON + MJPEG)
┌───────────────────────────────┴──────────────────────────────────────────┐
│  ON-ROBOT COMPUTER  (Raspberry Pi 5, ROS 2 Humble in Docker)             │
│                                                                          │
│  robot_dashboard ─ robot_skills ─ robot_navigation ─ robot_perception    │
│        │               │               │                  │              │
│        └──── /cmd_vel ─┴── Nav2 + SLAM ┴── /scan, camera, /odom, TF ─────│
└───────────────▲──────────────────────────────────────────────────────────┘
                │ serial
┌───────────────┴──────────────────────────────────────────────────────────┐
│  LOW-LEVEL CONTROLLER  — drive motors · encoders · IMU · battery · lights │
└──────────────────────────────────────────────────────────────────────────┘

            ▲ CycloneDDS / HTTP over the site network
┌───────────┴──────────────────────────────────────────────────────────────┐
│  OFF-BOARD GPU STATION  — YOLO detector · robot_ai (LLM) · robot_mcp     │
└──────────────────────────────────────────────────────────────────────────┘
```

Light, latency-critical work (drivers, teleop safety, navigation) runs **on the robot**. Heavy
inference (YOLO, LLM) runs on an **off-board GPU station** and talks to the robot over DDS or
plain HTTP.

### Data flow

```mermaid
flowchart LR
  LIDAR["2D LiDAR"] -->|/scan| bridge
  CAM["Stereo camera"] -->|compressed image| bridge
  BASE["Base controller"] -->|/odom, TF| bridge

  subgraph robot["On-robot"]
    bridge["Dashboard RosBridge"]
    teleop["TeleopService<br/>clamp · watchdog · e-stop"]
    skills["robot_skills<br/>RunSkill server"]
    nav["robot_navigation<br/>NavigateTo → Nav2"]
  end

  subgraph gpu["GPU station"]
    yolo["YOLO detector"]
    ai["robot_ai / robot_mcp"]
  end

  bridge --> teleop -->|/cmd_vel| BASE
  skills --> nav -->|navigate_to_pose| Nav2["Nav2 + SLAM"]
  bridge -->|MJPEG| yolo -->|/percepts| bridge
  ai -->|RunSkill goals| skills
  bridge -->|WebSocket| UI["React dashboard"]
```

---

## Repository layout

```
.
├── src/
│   ├── robot_interfaces/    # Custom msgs / srvs / actions (Percept, NavigateTo, RunSkill, SetMode)
│   ├── robot_dashboard/     # FastAPI + rclpy backend, React/TypeScript frontend
│   ├── robot_navigation/    # NavigateTo action server wrapping Nav2
│   ├── robot_perception/    # LiDAR/camera percepts + YOLO detector node
│   ├── robot_skills/        # RunSkill action server + behaviour mode server
│   ├── robot_manipulation/  # Actuator control (camera mount now, lift/fork mechanism next)
│   ├── robot_ai/            # LLM decision layer (GPU station)
│   ├── robot_mcp/           # MCP server exposing the robot as AI tools (GPU station)
│   └── robot_bringup/       # Launch files: robot, GPU station, explore + mapping
├── dev/                     # Env scripts, CycloneDDS config, standalone GPU detector
├── docs/                    # Interface, navigation, sensor and dev-setup reference
├── build_pi.sh              # Build the on-robot packages
└── build_wsl.sh             # Build the GPU-station packages
```

| Package | Runs on | Role |
|---|---|---|
| `robot_dashboard` | Robot | Web supervision and control console |
| `robot_interfaces` | Both | Shared message, service and action definitions |
| `robot_navigation` | Robot | Typed `NavigateTo` action with cancellation passed through to Nav2 |
| `robot_perception` | Robot + GPU | LiDAR percepts on the robot, YOLO detection on the GPU |
| `robot_skills` | Robot | Named skills, gated by the current behaviour mode |
| `robot_manipulation` | Robot | Actuator control for the handling mechanism |
| `robot_bringup` | Both | Launch composition |
| `robot_ai` | GPU | LLM that picks which skill to run |
| `robot_mcp` | GPU | `drive`, `navigate_to`, `run_skill`, `get_state` as MCP tools |

---

## Hardware

| Subsystem | Current build |
|---|---|
| Compute | Raspberry Pi 5 (on robot) + NVIDIA GPU workstation (off-board) |
| Middleware | ROS 2 Humble, CycloneDDS |
| Localisation sensors | 2D LiDAR (LD06), IMU, wheel encoders |
| Vision | OAK-D stereo camera |
| Drive | Differential drive through a serial low-level controller |
| Power | Lithium battery pack with voltage monitoring |
| Cargo handling | Lift / fork mechanism (in development) |

See [`docs/HARDWARE.md`](docs/HARDWARE.md) for wiring and device details.

---

## Getting started

### Prerequisites

- Robot computer running ROS 2 Humble, with the base, LiDAR and camera drivers working
- Development / GPU machine on the same network (Linux or WSL2), with ROS 2 Humble
- Node.js LTS for building the dashboard frontend
- Optional: an NVIDIA GPU for real-time YOLO

### 1. Clone and configure

```bash
git clone https://github.com/Greninja44/Autonomous-Cargo-Handling-Robots-for-Ports-and-Marine-Warehouses.git ~/robot_ws
cd ~/robot_ws
cp src/robot_dashboard/config/dashboard.yaml.example src/robot_dashboard/config/dashboard.yaml
```

Set a control token in `dashboard.yaml`. Without one the dashboard stays read-only:

```bash
python3 -c "import secrets; print(secrets.token_urlsafe(24))"
```

### 2. Build the dashboard frontend

```bash
cd src/robot_dashboard/frontend
npm install && npm run build
cd ~/robot_ws
```

### 3. Build the ROS packages

```bash
# On the robot
./build_pi.sh

# On the GPU station
./build_wsl.sh
```

### 4. Deploy to the robot

```bash
rsync -az --exclude build --exclude install --exclude log --exclude node_modules \
  ~/robot_ws/ <robot-user>@<robot-ip>:~/robot_ws/
```

Then run `./build_pi.sh` on the robot.

---

## Running the robot

**On the robot:**

```bash
source ~/robot_ws/install/setup.bash
ros2 launch robot_bringup robot_pi.launch.py       # dashboard, skills, navigation, perception
```

**Autonomous exploration and live mapping:**

```bash
ros2 launch robot_bringup explore_mapping.launch.py
```

**On the GPU station:**

```bash
source ~/robot_ws/install/setup.bash
ros2 launch robot_bringup robot_wsl.launch.py      # YOLO detector, AI node, MCP server
```

If DDS discovery between machines isn't available, run the HTTP-only detector instead:

```bash
~/robot_ws/.venv-detector/bin/python3 dev/gpu_detector.py \
  --url http://<robot-ip>:8080 --token <control-token>
```

Then open **`http://<robot-ip>:8080`** in a browser.

---

## Web dashboard

| Page | Purpose |
|---|---|
| **Dashboard** | Battery, system load, ROS health, pose at a glance |
| **Manual Control** | Joystick / WASD / gamepad driving next to the live camera with the YOLO overlay |
| **Sensors** | LiDAR scan, IMU and compass, odometry trail, TF health |
| **Navigation** | Live map, click-to-goal, saved waypoints (docks, racks, staging lanes), cancel |
| **Robot Controls** | Start or stop SLAM and Nav2, save maps, lights |
| **Logs** | Live `/rosout` with filtering, search and export |
| **Settings** | Control token, ROS domain and DDS information |

---

## Skills and modes

The robot always has one **behaviour mode**, set through the `SetMode` service: `idle`,
`teleop`, `explore`, `track`, `dock` or `ai`. Skills that move the robot only run in an
autonomous mode, so an automated task can't fight a human who is holding the joystick.

| Skill | What it does |
|---|---|
| `stop` | Zero velocity. Allowed in every mode as a safety override |
| `goto` | Navigate to a pose through `robot_navigation` |
| `rotate360` | Turn once in place |
| `look_around` | Turn with pauses at 8 headings to survey the area |
| `explore_room` | Frontier-based autonomous exploration |
| `demo` | Test skill for checking the mode gate |

Planned cargo skills: `dock_to_load`, `pick`, `place`, `deliver`, `return_home`.

```bash
ros2 action send_goal /run_skill robot_interfaces/action/RunSkill "{skill: goto, args: ['x=2.0','y=1.5']}"
```

---

## Custom ROS interfaces

| Interface | Type | Purpose |
|---|---|---|
| `Percept` | msg | One detection: label, confidence, position, bearing, normalised bounding box |
| `NavigateTo` | action | Typed navigation goal with tolerance; reports distance remaining |
| `RunSkill` | action | Run a named skill with `key=value` args; reports progress |
| `SetMode` | srv | Change the robot's behaviour mode |

---

## Safety

- **Read-only by default.** Driving, SLAM control, lights and reboot all need a control token.
- **Server-side teleop protection.** Speed limits, a 300 ms input watchdog that stops the robot
  automatically, a single-driver lease, and a hard e-stop that overrides everything.
- **Mode-gated autonomy.** Motion skills can't run while a human has control.
- **Allowlisted launches only.** The dashboard can only start a fixed set of launch files, never
  arbitrary commands.
- **Destructive actions are opt-in.** Reboot and shutdown stay disabled unless a config flag
  turns them on.

> ⚠️ Test new motion code with the drive wheels off the ground or in a cleared area. Never run
> autonomous modes near people without a physical e-stop within reach.

---

## Roadmap

- [x] Web supervision dashboard
- [x] SLAM mapping and Nav2 navigation
- [x] Autonomous frontier exploration
- [x] Live YOLO detection overlay
- [x] Typed skill and mode framework
- [ ] Lift / fork mechanism and `robot_manipulation` control
- [ ] Cargo detection and pose estimation (pallets, crates, fiducial tags)
- [ ] Depth fusion for 3D percepts
- [ ] Precision docking to cargo and loading bays
- [ ] Pick → transport → place mission pipeline
- [ ] LLM task layer with natural-language orders through MCP
- [ ] Multi-robot coordination and a shared task queue
- [ ] Weatherproofing for outdoor quay operation

---

## Documentation

| Doc | Contents |
|---|---|
| [SYSTEM_ARCHITECTURE.md](docs/SYSTEM_ARCHITECTURE.md) | Architecture and extension points |
| [TOPICS.md](docs/TOPICS.md) · [SERVICES.md](docs/SERVICES.md) · [ACTIONS.md](docs/ACTIONS.md) | ROS interface reference |
| [TF_TREE.md](docs/TF_TREE.md) | Coordinate frames |
| [NAVIGATION.md](docs/NAVIGATION.md) | Nav2, SLAM, localisation, exploration |
| [CAMERA.md](docs/CAMERA.md) · [LIDAR.md](docs/LIDAR.md) | Sensor pipelines |
| [HARDWARE.md](docs/HARDWARE.md) | Electronics and wiring |
| [DOCKER.md](docs/DOCKER.md) | Container setup |
| [DASHBOARD_DESIGN.md](docs/DASHBOARD_DESIGN.md) | Dashboard design |
| [DEV_SETUP.md](docs/DEV_SETUP.md) | Dev environment (WSL, CycloneDDS, VS Code) |
