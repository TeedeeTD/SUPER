#!/usr/bin/env python3
"""Generate a large Gazebo Harmonic forest world for SUPER UAV navigation."""

import argparse
import math
import os
import random

TREE_URIS = [
    "https://fuel.ignitionrobotics.org/1.0/OpenRobotics/models/Oak Tree",
    "https://fuel.ignitionrobotics.org/1.0/OpenRobotics/models/Pine Tree",
]


def sample_trees(
    forest_size: float,
    num_trees: int,
    min_spacing: float,
    clearing_radius: float,
    seed: int,
) -> list[tuple[float, float, float, str]]:
    rng = random.Random(seed)
    half = forest_size * 0.5
    min_sq = min_spacing * min_spacing
    clr_sq = clearing_radius * clearing_radius

    placed: list[tuple[float, float, float, str]] = []
    max_attempts = num_trees * 80
    attempts = 0

    while len(placed) < num_trees and attempts < max_attempts:
        attempts += 1
        x = rng.uniform(-half, half)
        y = rng.uniform(-half, half)
        if x * x + y * y < clr_sq:
            continue
        if any((x - px) ** 2 + (y - py) ** 2 < min_sq for px, py, _, _ in placed):
            continue
        yaw = rng.uniform(0.0, 2.0 * math.pi)
        uri = rng.choice(TREE_URIS)
        placed.append((x, y, yaw, uri))

    return placed


def build_sdf(
    forest_size: float,
    ground_size: float,
    trees: list[tuple[float, float, float, str]],
) -> str:
    lines = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<sdf version="1.9">',
        '  <world name="forest">',
        '    <physics type="ode">',
        "      <max_step_size>0.004</max_step_size>",
        "      <real_time_factor>1.0</real_time_factor>",
        "      <real_time_update_rate>250</real_time_update_rate>",
        "    </physics>",
        "    <gravity>0 0 -9.8</gravity>",
        "    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>",
        '    <atmosphere type="adiabatic"/>',
        "    <scene>",
        "      <grid>false</grid>",
        "      <ambient>0.45 0.45 0.45 1</ambient>",
        "      <background>0.65 0.78 0.90 1</background>",
        "      <shadows>false</shadows>",
        "      <sky>",
        "        <clouds>true</clouds>",
        "      </sky>",
        "    </scene>",
        "",
        f"    <!-- Continuous {ground_size:.0f}m x {ground_size:.0f}m forest floor -->",
        '    <model name="ground_plane">',
        "      <static>true</static>",
        '      <link name="link">',
        '        <collision name="collision">',
        "          <geometry>",
        "            <plane>",
        "              <normal>0 0 1</normal>",
        f"              <size>{ground_size:.1f} {ground_size:.1f}</size>",
        "            </plane>",
        "          </geometry>",
        "          <surface>",
        "            <friction>",
        "              <ode>",
        "                <mu>0.8</mu>",
        "                <mu2>0.8</mu2>",
        "              </ode>",
        "            </friction>",
        "          </surface>",
        "        </collision>",
        '        <visual name="visual">',
        "          <geometry>",
        "            <plane>",
        "              <normal>0 0 1</normal>",
        f"              <size>{ground_size:.1f} {ground_size:.1f}</size>",
        "            </plane>",
        "          </geometry>",
        "          <material>",
        "            <ambient>0.24 0.31 0.17 1</ambient>",
        "            <diffuse>0.33 0.42 0.23 1</diffuse>",
        "            <specular>0.04 0.04 0.04 1</specular>",
        "          </material>",
        "        </visual>",
        "      </link>",
        "    </model>",
        "",
        '    <light name="sunUTC" type="directional">',
        "      <pose>0 0 500 0 0 0</pose>",
        "      <cast_shadows>false</cast_shadows>",
        "      <intensity>1.1</intensity>",
        "      <direction>0.2 0.5 -0.85</direction>",
        "      <diffuse>0.92 0.92 0.88 1</diffuse>",
        "      <specular>0.25 0.25 0.25 1</specular>",
        "      <attenuation>",
        "        <range>2000</range>",
        "        <linear>0</linear>",
        "        <constant>1</constant>",
        "        <quadratic>0</quadratic>",
        "      </attenuation>",
        "    </light>",
        "",
        "    <spherical_coordinates>",
        "      <surface_model>EARTH_WGS84</surface_model>",
        "      <world_frame_orientation>ENU</world_frame_orientation>",
        "      <latitude_deg>47.397971057728974</latitude_deg>",
        "      <longitude_deg>8.546163739800146</longitude_deg>",
        "      <elevation>0</elevation>",
        "    </spherical_coordinates>",
        "",
        f"    <!-- {len(trees)} trees across {forest_size:.0f}m x {forest_size:.0f}m -->",
    ]

    for idx, (x, y, yaw, uri) in enumerate(trees):
        lines.extend([
            "    <include>",
            f"      <uri>{uri}</uri>",
            f"      <name>tree_{idx:03d}</name>",
            f"      <pose>{x:.3f} {y:.3f} 0 0 0 {yaw:.4f}</pose>",
            "    </include>",
        ])

    lines.extend(["  </world>", "</sdf>", ""])
    return "\n".join(lines)


def main() -> None:
    script_dir = os.path.dirname(os.path.abspath(__file__))
    default_out = os.path.normpath(os.path.join(script_dir, "..", "worlds", "forest.sdf"))

    parser = argparse.ArgumentParser(description="Generate a large Gazebo Harmonic forest world.")
    parser.add_argument("--size", type=float, default=200.0, help="Forest side length in meters (default: 200)")
    parser.add_argument("--ground-size", type=float, default=500.0, help="Ground plane size in meters (default: 500)")
    parser.add_argument("--trees", type=int, default=220, help="Target number of trees (default: 220)")
    parser.add_argument("--min-spacing", type=float, default=7.5, help="Min spacing between tree trunks in meters")
    parser.add_argument("--clearing-radius", type=float, default=7.5, help="Takeoff clearing radius at origin")
    parser.add_argument("--seed", type=int, default=42, help="RNG seed")
    parser.add_argument("--output", type=str, default=default_out, help="Output SDF path")
    args = parser.parse_args()

    trees = sample_trees(args.size, args.trees, args.min_spacing, args.clearing_radius, args.seed)
    sdf = build_sdf(args.size, args.ground_size, trees)

    os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
    with open(args.output, "w", encoding="utf-8") as f:
        f.write(sdf)

    print(f"Generated {len(trees)} trees across {args.size:.0f}m x {args.size:.0f}m "
          f"(ground {args.ground_size:.0f}m x {args.ground_size:.0f}m) -> {args.output}")


if __name__ == "__main__":
    main()
