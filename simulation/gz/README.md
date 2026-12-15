# SUPER Gazebo Harmonic Simulation Library (`simulation/gz`)

Structured after PX4's `Tools/simulation/gz/`, containing standalone Gazebo Harmonic (`gz-sim8`) models, worlds, and `server.config` tailored to the **SUPER** MAV platform (no PX4 runtime required).

## Directory Layout

```text
simulation/gz/
├── server.config                  # Standard Gazebo Harmonic world plugins (ogre2 sensors)
├── models/
│   ├── super_uav_base/            # 280 mm wheelbase X-quad airframe (1.345 kg base + 4x 7.5 g rotors)
│   ├── super_uav/                 # super_uav_base + MulticopterMotorModel + OdometryPublisher
│   ├── lidar_3d/                  # 3D GPU LiDAR cloned from lidar_2d_v2 (265 g, 360x32, -7..+52 deg VFOV)
│   └── super_uav_lidar_3d/        # Complete SUPER UAV (1.640 kg total, TWR > 5.0)
└── worlds/
    ├── default.sdf                # Empty ground plane world
    ├── walls.sdf                  # Simple box walls world
    ├── pillars.sdf                # Offline 3D obstacle field for SUPER planner testing
    ├── forest.sdf                 # 200m x 200m 3D forest (500m x 500m floor, ~220 Oak/Pine trees)
    ├── city.sdf                   # 240m x 240m dense high-rise urban world with skybridges
    ├── maze.sdf                   # 90m x 90m 3D maze with 8m walls & overhead arches
    ├── world_spawns.yaml          # Safe spawn coordinates (S1) for world-collection maps
    └── F1..F5, LS1, MO, P, RP, SC # 43 benchmark worlds imported from mertgulerx/world-collection
└── scripts/
    ├── generate_forest_world.py   # Procedural generator to resize/re-seed forest.sdf
    ├── generate_city_world.py     # Procedural generator to customize city.sdf
    └── generate_maze_world.py     # Procedural generator for 3D braided mazes
```

## Key Physical Dimensions (Matching SUPER Hardware & `super_planner` Config)

| Parameter | Value | Notes |
| --- | --- | --- |
| Wheelbase (motor-to-motor diagonal) | `280 mm` (`0.28 m`) | Motors at `(±0.099, ±0.099, 0.035) m` |
| Total takeoff mass | `1.640 kg` | `1.345 kg` base + `0.030 kg` rotors + `0.265 kg` LiDAR |
| Max thrust per motor / total | `23.56 N` / `94.2 N` | `k_f = 8.54858e-6`, `maxRotVelocity = 1660 rad/s` (TWR ≈ 5.85) |
| LiDAR (`lidar_3d`) | `360 x 32` @ `10 Hz` | `-180°..+180°` HFOV, `-7°..+52°` VFOV, range `0.25..40 m` |

## Usage

```bash
export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:$(pwd)/models:$(pwd)/worlds
export GZ_SIM_SERVER_CONFIG_PATH=$(pwd)/server.config
gz sim -r pillars.sdf
```
