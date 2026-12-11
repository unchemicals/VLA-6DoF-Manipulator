# Migration Plan: Legacy ROS 1 -> ROS 2 Humble + SmolVLA + Web Portfolio

## Why the Overhaul

The old `catkin_ws` setup (`archive/legacy_ros1/`) ran on ROS 1 Noetic + Gazebo Classic with a SolidWorks-exported 5-DoF arm + 2-finger parallel gripper. That setup hit a few hard walls:

- **5-DoF arm kinematics**: KDL IK couldn't satisfy full SE(3) orientation constraints, so `position_only_ik: true` was used as a workaround. The gripper reached the target point from random angles and knocked the cube over.
- **Reachability gap**: the base sits on the workbench at `z = 0.90 m`, while the arm can only reach `z >= 1.00 m`. A static `pedestal.sdf` was needed just to lift the cube into reach, which prevents randomizing object positions across the table.
- **SW2URDF mesh offsets**: `joint_6`/`joint_7` have a `+0.54` offset cancelled out by `-0.60` inside the finger STLs, which causes headaches in collision geometry and web URDF loaders.
- **No grasp physics**: no contact friction tuning (`mu1`/`mu2`) on the fingers or target box.
- **Divergent URDFs & launch bugs**: two separate URDFs (`gazebo_robot_arm_urdf.urdf` vs `robot_arm_urdf.urdf`) with duplicate `gazebo_ros_control` plugins and a broken `gazebo.launch`.

Rather than patching a 5-DoF CAD export without the original `.SLDASM` source, this repo migrates to a clean **UR5e + Robotiq 2F-85** 6-DoF manipulator on **ROS 2 Humble + Headless Gazebo Fortress + MoveIt 2**, while keeping the legacy ROS 1 packages under `archive/legacy_ros1/` for reference.

## Target Stack & Hardware Constraints

- **Runtime**: Docker Compose on WSL2 Ubuntu 22.04 (keeps ROS 2 Humble Python 3.10 isolated from PyTorch/LeRobot dependencies).
- **Sim**: Headless Gazebo Fortress (`gz sim -s -r --headless-rendering`) + `gz_ros2_control` + MoveIt 2.
- **VLA**: SmolVLA (~450M params, `bf16` inference) fine-tuned on synthetic MoveIt 2 tabletop pick-and-place episodes.
- **GPU Budget (RTX 4050, 6 GB VRAM)**:
  - SmolVLA (`bf16`): ~1.2 - 1.8 GB
  - Headless Gazebo EGL camera rendering (`256x256` @ 10-15 Hz): ~0.4 - 0.7 GB
  - OS / WSL2 / CUDA overhead: ~0.8 - 1.0 GB
  - Total: ~2.5 - 3.5 GB / 6.0 GB
- **Web Frontend**: Three.js (`urdf-loader`) driven by lightweight `/joint_states` WebSocket telemetry, low-res camera preview, and a telemetry panel (prompt, action chunks, inference latency).
- **Dual-Mode**: Live Mode via Cloudflare Tunnel (single-user queue + auto-reset) with automatic fallback to Offline Replay Mode using recorded trajectories when the local machine is off.

## Roadmap

### Phase 1 - Repo & Docker Environment (current)
- [x] Archive legacy ROS 1 packages under `archive/legacy_ros1/`
- [x] Set up monorepo layout (`ros2_ws/`, `vla_server/`, `web_frontend/`, `docker/`, `docs/`)
- [x] Add `Dockerfile.ros2` (Ubuntu 22.04 + ROS 2 Humble + Gazebo Fortress + MoveIt 2)
- [x] Add `Dockerfile.vla` (CUDA 12.1 + PyTorch + LeRobot/SmolVLA + FastAPI)
- [x] Add `docker-compose.yml` with NVIDIA GPU passthrough

### Phase 2 - ROS 2 + Headless Gazebo + MoveIt 2 (done)
- [x] Set up `manipulator_description` with UR5e + Robotiq 2F-85 Xacro, workbench, color cubes, and dual cameras (overhead + wrist at `256x256`)
- [x] Configure `gz_ros2_control` joint trajectory controllers and gripper friction/contact parameters
- [x] Launch Gazebo Fortress headless with `ros_gz_bridge` for `/clock`, camera images, and object reset services
- [x] Set up MoveIt 2 (`manipulator_moveit_config`) and verify reliable top-down SE(3) grasps across the full tabletop without any pedestal
- [x] Verify VRAM stays under 1 GB for the sim container on RTX 4050

### Phase 3 - Synthetic Data Collection & SmolVLA
- [ ] Build automated MoveIt 2 pick-and-place script (`manipulator_tasks/data_collector.py`) with randomized cube colors/poses
- [ ] Record 50-150 validated episodes (overhead RGB, wrist RGB, joint states, target actions, language prompt)
- [ ] Convert recorded episodes to LeRobot v2 dataset format
- [ ] Fine-tune SmolVLA on the tabletop dataset (cloud GPU for training, local RTX 4050 for inference)
- [ ] Wire up low-VRAM `bf16` inference server + ROS 2 closed-loop action chunk controller

### Phase 4 - Interactive Web Portfolio & Dual-Mode Deployment
- [ ] Build FastAPI WebSocket bridge (`/joint_states` downsampled 20-30 Hz, low-res JPEG camera feed, prompt input, single-user queue, auto-reset, `/health`)
- [ ] Build Three.js (`urdf-loader`) web frontend with real-time joint sync and "Under the Hood" telemetry panel
- [ ] Export 3-5 real simulation episodes for Offline Replay Mode fallback
- [ ] Deploy static frontend and expose local bridge via Cloudflare Tunnel
