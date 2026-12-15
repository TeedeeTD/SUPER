#!/usr/bin/env python3
"""Generate a dense high-rise urban Gazebo Harmonic world for SUPER UAV navigation."""

import argparse
import math
import os
import random

# Realistic architectural palette (ambient, diffuse, specular)
BUILDING_PALETTE = [
    ("0.20 0.27 0.36 1", "0.30 0.42 0.56 1", "0.45 0.50 0.55 1"),  # Cool blue glass
    ("0.28 0.30 0.33 1", "0.45 0.48 0.52 1", "0.35 0.35 0.35 1"),  # Silver steel/concrete
    ("0.34 0.31 0.27 1", "0.52 0.47 0.40 1", "0.15 0.15 0.15 1"),  # Warm sandstone
    ("0.16 0.19 0.23 1", "0.24 0.28 0.34 1", "0.40 0.45 0.50 1"),  # Dark slate glass
    ("0.19 0.28 0.28 1", "0.29 0.43 0.42 1", "0.40 0.45 0.45 1"),  # Muted teal glass
    ("0.32 0.32 0.34 1", "0.50 0.50 0.53 1", "0.20 0.20 0.20 1"),  # Light concrete
]


def _box_link(
    name: str,
    pose: str,
    sx: float,
    sy: float,
    sz: float,
    ambient: str,
    diffuse: str,
    specular: str,
    collide: bool = True,
) -> list[str]:
    lines = [
        f'      <link name="{name}">',
        f"        <pose>{pose}</pose>",
    ]
    if collide:
        lines.extend([
            '        <collision name="collision">',
            "          <geometry>",
            f"            <box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box>",
            "          </geometry>",
            "        </collision>",
        ])
    lines.extend([
        '        <visual name="visual">',
        "          <geometry>",
        f"            <box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box>",
        "          </geometry>",
        "          <material>",
        f"            <ambient>{ambient}</ambient>",
        f"            <diffuse>{diffuse}</diffuse>",
        f"            <specular>{specular}</specular>",
        "          </material>",
        "        </visual>",
        "      </link>",
    ])
    return lines


def generate_city(
    city_size: float,
    ground_size: float,
    cell_size: float,
    street_width: float,
    min_height: float,
    max_height: float,
    plaza_radius: float,
    skybridge_prob: float,
    seed: int,
) -> tuple[str, int, int]:
    rng = random.Random(seed)
    half_count = max(1, int(round((city_size * 0.5) / cell_size)))
    coords = [(i + 0.5) * cell_size for i in range(-half_count, half_count)]
    max_footprint = max(4.0, cell_size - street_width)
    min_footprint = max(4.0, max_footprint * 0.78)

    lines = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<sdf version="1.9">',
        '  <world name="city">',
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
        "      <ambient>0.48 0.48 0.50 1</ambient>",
        "      <background>0.68 0.78 0.88 1</background>",
        "      <shadows>false</shadows>",
        "      <sky>",
        "        <clouds>true</clouds>",
        "      </sky>",
        "    </scene>",
        "",
        f"    <!-- Continuous {ground_size:.0f}m x {ground_size:.0f}m asphalt ground -->",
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
        "              <ode><mu>0.85</mu><mu2>0.85</mu2></ode>",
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
        "            <ambient>0.16 0.16 0.18 1</ambient>",
        "            <diffuse>0.22 0.22 0.24 1</diffuse>",
        "            <specular>0.06 0.06 0.06 1</specular>",
        "          </material>",
        "        </visual>",
        "      </link>",
        "    </model>",
        "",
        "    <!-- Takeoff helipad & central avenue visual markings -->",
        '    <model name="urban_markings">',
        "      <static>true</static>",
        '      <link name="helipad_base">',
        "        <pose>0 0 0.004 0 0 0</pose>",
        '        <visual name="pad">',
        "          <geometry><cylinder><radius>2.2</radius><length>0.008</length></cylinder></geometry>",
        "          <material><ambient>0.25 0.25 0.28 1</ambient><diffuse>0.32 0.32 0.35 1</diffuse></material>",
        "        </visual>",
        '        <visual name="ring">',
        "          <pose>0 0 0.005 0 0 0</pose>",
        "          <geometry><cylinder><radius>1.8</radius><length>0.002</length></cylinder></geometry>",
        "          <material><ambient>0.85 0.65 0.10 1</ambient><diffuse>0.95 0.75 0.15 1</diffuse></material>",
        "        </visual>",
        '        <visual name="inner">',
        "          <pose>0 0 0.006 0 0 0</pose>",
        "          <geometry><cylinder><radius>1.55</radius><length>0.002</length></cylinder></geometry>",
        "          <material><ambient>0.20 0.20 0.22 1</ambient><diffuse>0.26 0.26 0.28 1</diffuse></material>",
        "        </visual>",
        "      </link>",
    ]

    # Visual avenue strips along main axes every 3 cells
    span = len(coords) * cell_size
    for k in (-len(coords) // 2 + 1, 0, len(coords) // 2 - 1):
        offset = k * cell_size
        lines.extend([
            f'      <link name="avenue_x_{k}">',
            f"        <pose>0 {offset:.2f} 0.002 0 0 0</pose>",
            '        <visual name="v">',
            f"          <geometry><box><size>{span:.1f} 0.35 0.004</size></box></geometry>",
            "          <material><ambient>0.65 0.60 0.25 1</ambient><diffuse>0.75 0.70 0.30 1</diffuse></material>",
            "        </visual>",
            "      </link>",
            f'      <link name="avenue_y_{k}">',
            f"        <pose>{offset:.2f} 0 0.002 0 0 0</pose>",
            '        <visual name="v">',
            f"          <geometry><box><size>0.35 {span:.1f} 0.004</size></box></geometry>",
            "          <material><ambient>0.65 0.60 0.25 1</ambient><diffuse>0.75 0.70 0.30 1</diffuse></material>",
            "        </visual>",
            "      </link>",
        ])
    lines.append("    </model>")
    lines.append("")

    lines.extend([
        '    <light name="sunUTC" type="directional">',
        "      <pose>0 0 500 0 0 0</pose>",
        "      <cast_shadows>false</cast_shadows>",
        "      <intensity>1.1</intensity>",
        "      <direction>0.25 0.55 -0.80</direction>",
        "      <diffuse>0.92 0.92 0.90 1</diffuse>",
        "      <specular>0.30 0.30 0.30 1</specular>",
        "      <attenuation><range>2000</range><linear>0</linear><constant>1</constant><quadratic>0</quadratic></attenuation>",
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
    ])

    buildings: dict[tuple[int, int], tuple[float, float, float, float, float]] = {}
    b_idx = 0

    for ix, cx in enumerate(coords):
        for iy, cy in enumerate(coords):
            # Widen central crossroad avenues slightly
            if math.hypot(cx, cy) < plaza_radius:
                continue

            wx = rng.uniform(min_footprint, max_footprint)
            wy = rng.uniform(min_footprint, max_footprint)
            if abs(cx) < cell_size * 0.75:
                wx = min(wx, max_footprint * 0.90)
            if abs(cy) < cell_size * 0.75:
                wy = min(wy, max_footprint * 0.90)

            h = rng.uniform(min_height, max_height)
            amb, diff, spec = rng.choice(BUILDING_PALETTE)

            lines.extend([
                f'    <model name="tower_{b_idx:03d}">',
                "      <static>true</static>",
                f"      <pose>{cx:.2f} {cy:.2f} 0 0 0 0</pose>",
            ])
            lines.extend(_box_link("base_tower", f"0 0 {h * 0.5:.3f} 0 0 0", wx, wy, h, amb, diff, spec))

            # Architectural upper setback & rooftop penthouse on taller buildings
            if h > 28.0 and rng.random() < 0.65:
                top_h = rng.uniform(6.0, 14.0)
                top_wx = wx * rng.uniform(0.55, 0.75)
                top_wy = wy * rng.uniform(0.55, 0.75)
                lines.extend(
                    _box_link(
                        "upper_tier",
                        f"0 0 {h + top_h * 0.5:.3f} 0 0 0",
                        top_wx,
                        top_wy,
                        top_h,
                        amb,
                        diff,
                        spec,
                    )
                )
                roof_z = h + top_h
            else:
                roof_z = h

            if rng.random() < 0.5:
                mech_h = rng.uniform(1.8, 3.5)
                lines.extend(
                    _box_link(
                        "rooftop_mech",
                        f"0 0 {roof_z + mech_h * 0.5:.3f} 0 0 0",
                        wx * 0.30,
                        wy * 0.30,
                        mech_h,
                        "0.22 0.22 0.24 1",
                        "0.32 0.32 0.35 1",
                        "0.2 0.2 0.2 1",
                    )
                )

            lines.append("    </model>")
            buildings[(ix, iy)] = (cx, cy, wx, wy, h)
            b_idx += 1

    # Add elevated skybridges connecting neighboring skyscrapers
    bridge_idx = 0
    for (ix, iy), (cx, cy, wx, wy, h) in sorted(buildings.items()):
        for dx, dy in ((1, 0), (0, 1)):
            nb = (ix + dx, iy + dy)
            if nb not in buildings or rng.random() >= skybridge_prob:
                continue
            ncx, ncy, nwx, nwy, nh = buildings[nb]
            # Avoid spanning directly across the central takeoff avenues at x=0 or y=0
            if (cx * ncx < 0) or (cy * ncy < 0):
                continue
            bz = rng.uniform(6.5, min(15.0, h - 4.0, nh - 4.0))
            if dx == 1:
                x0 = cx + wx * 0.5
                x1 = ncx - nwx * 0.5
                gap = x1 - x0
                if gap <= 1.5:
                    continue
                bx = 0.5 * (x0 + x1)
                by = 0.5 * (cy + ncy)
                bsx, bsy = gap + 0.4, rng.uniform(2.6, 3.8)
            else:
                y0 = cy + wy * 0.5
                y1 = ncy - nwy * 0.5
                gap = y1 - y0
                if gap <= 1.5:
                    continue
                bx = 0.5 * (cx + ncx)
                by = 0.5 * (y0 + y1)
                bsx, bsy = rng.uniform(2.6, 3.8), gap + 0.4

            lines.extend([
                f'    <model name="skybridge_{bridge_idx:03d}">',
                "      <static>true</static>",
                f"      <pose>{bx:.2f} {by:.2f} {bz:.2f} 0 0 0</pose>",
            ])
            lines.extend(
                _box_link(
                    "bridge_span",
                    "0 0 0 0 0 0",
                    bsx,
                    bsy,
                    1.8,
                    "0.24 0.30 0.38 1",
                    "0.36 0.45 0.56 1",
                    "0.4 0.45 0.5 1",
                )
            )
            lines.append("    </model>")
            bridge_idx += 1

    lines.extend(["  </world>", "</sdf>", ""])
    return "\n".join(lines), b_idx, bridge_idx


def main() -> None:
    script_dir = os.path.dirname(os.path.abspath(__file__))
    default_out = os.path.normpath(os.path.join(script_dir, "..", "worlds", "city.sdf"))

    parser = argparse.ArgumentParser(description="Generate a dense high-rise urban Gazebo Harmonic world.")
    parser.add_argument("--size", type=float, default=240.0, help="City footprint side length in meters (default: 240)")
    parser.add_argument("--ground-size", type=float, default=500.0, help="Asphalt ground size in meters (default: 500)")
    parser.add_argument("--cell-size", type=float, default=18.0, help="Plot grid spacing in meters (default: 18)")
    parser.add_argument("--street-width", type=float, default=5.5, help="Min street gap between buildings (default: 5.5)")
    parser.add_argument("--min-height", type=float, default=16.0, help="Min skyscraper height in meters (default: 16)")
    parser.add_argument("--max-height", type=float, default=65.0, help="Max skyscraper height in meters (default: 65)")
    parser.add_argument("--plaza-radius", type=float, default=14.0, help="Takeoff plaza radius at origin (default: 14)")
    parser.add_argument("--skybridge-prob", type=float, default=0.18, help="Skybridge probability between neighbors")
    parser.add_argument("--seed", type=int, default=42, help="RNG seed")
    parser.add_argument("--output", type=str, default=default_out, help="Output SDF path")
    args = parser.parse_args()

    sdf, num_b, num_br = generate_city(
        args.size,
        args.ground_size,
        args.cell_size,
        args.street_width,
        args.min_height,
        args.max_height,
        args.plaza_radius,
        args.skybridge_prob,
        args.seed,
    )

    os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
    with open(args.output, "w", encoding="utf-8") as f:
        f.write(sdf)

    print(f"Generated {num_b} skyscrapers + {num_br} skybridges across {args.size:.0f}m x {args.size:.0f}m "
          f"(ground {args.ground_size:.0f}m x {args.ground_size:.0f}m) -> {args.output}")


if __name__ == "__main__":
    main()
