#!/usr/bin/env python3
"""Generate a 3D braided maze world for Gazebo Harmonic and SUPER UAV navigation."""

import argparse
import os
import random


def generate_braided_maze(
    cols: int,
    rows: int,
    braid_prob: float,
    seed: int,
) -> tuple[list[list[bool]], list[list[bool]]]:
    """Return (h_walls, v_walls) for a (rows x cols) cell grid with center clearing."""
    rng = random.Random(seed)
    # h_walls[r][c]: wall on bottom edge of cell (r, c), r in [0..rows]
    # v_walls[r][c]: wall on left edge of cell (r, c), c in [0..cols]
    h_walls = [[True for _ in range(cols)] for _ in range(rows + 1)]
    v_walls = [[True for _ in range(cols + 1)] for _ in range(rows)]
    visited = [[False for _ in range(cols)] for _ in range(rows)]

    # Open 4 perimeter exits at midpoints
    mid_c = cols // 2
    mid_r = rows // 2
    h_walls[0][mid_c] = False
    h_walls[rows][mid_c] = False
    v_walls[mid_r][0] = False
    v_walls[mid_r][cols] = False

    def neighbors(r: int, c: int) -> list[tuple[int, int, str]]:
        res = []
        if r + 1 < rows:
            res.append((r + 1, c, "N"))
        if r - 1 >= 0:
            res.append((r - 1, c, "S"))
        if c + 1 < cols:
            res.append((r, c + 1, "E"))
        if c - 1 >= 0:
            res.append((r, c - 1, "W"))
        return res

    def remove_wall(r: int, c: int, d: str) -> None:
        if d == "N":
            h_walls[r + 1][c] = False
        elif d == "S":
            h_walls[r][c] = False
        elif d == "E":
            v_walls[r][c + 1] = False
        elif d == "W":
            v_walls[r][c] = False

    # Iterative randomized DFS
    stack = [(mid_r, mid_c)]
    visited[mid_r][mid_c] = True
    while stack:
        r, c = stack[-1]
        unvisited = [(nr, nc, d) for nr, nc, d in neighbors(r, c) if not visited[nr][nc]]
        if not unvisited:
            stack.pop()
            continue
        nr, nc, d = rng.choice(unvisited)
        remove_wall(r, c, d)
        visited[nr][nc] = True
        stack.append((nr, nc))

    # Open center takeoff cell & its 4 cardinal connections slightly for safe spawn
    for nr, nc, d in neighbors(mid_r, mid_c):
        if rng.random() < 0.75:
            remove_wall(mid_r, mid_c, d)

    # Braid dead-ends & extra loops so UAV has multiple route choices
    for r in range(rows):
        for c in range(cols):
            closed = []
            if r + 1 < rows and h_walls[r + 1][c]:
                closed.append("N")
            if r - 1 >= 0 and h_walls[r][c]:
                closed.append("S")
            if c + 1 < cols and v_walls[r][c + 1]:
                closed.append("E")
            if c - 1 >= 0 and v_walls[r][c]:
                closed.append("W")
            if len(closed) == 3 or (closed and rng.random() < braid_prob):
                remove_wall(r, c, rng.choice(closed))

    return h_walls, v_walls


def build_maze_sdf(
    maze_size: float,
    cell_size: float,
    wall_height: float,
    wall_thickness: float,
    braid_prob: float,
    arch_prob: float,
    seed: int,
) -> tuple[str, int, int]:
    rng = random.Random(seed)
    n = max(5, int(round(maze_size / cell_size)))
    if n % 2 == 0:
        n += 1  # Odd grid ensures (0, 0) is the exact center cell
    actual_size = n * cell_size
    half = actual_size * 0.5
    ground_size = max(210.0, actual_size + 80.0)

    h_walls, v_walls = generate_braided_maze(n, n, braid_prob, seed)
    exit_offset = half + 1.5

    lines = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<sdf version="1.9">',
        '  <world name="maze">',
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
        "      <ambient>0.48 0.48 0.52 1</ambient>",
        "      <background>0.68 0.78 0.88 1</background>",
        "      <shadows>false</shadows>",
        "      <sky><clouds>true</clouds></sky>",
        "    </scene>",
        "",
        f"    <!-- Continuous {ground_size:.0f}m x {ground_size:.0f}m floor -->",
        '    <model name="ground_plane">',
        "      <static>true</static>",
        '      <link name="link">',
        '        <collision name="collision">',
        f"          <geometry><plane><normal>0 0 1</normal><size>{ground_size:.1f} {ground_size:.1f}</size></plane></geometry>",
        "          <surface><friction><ode><mu>0.85</mu><mu2>0.85</mu2></ode></friction></surface>",
        "        </collision>",
        '        <visual name="visual">',
        f"          <geometry><plane><normal>0 0 1</normal><size>{ground_size:.1f} {ground_size:.1f}</size></plane></geometry>",
        "          <material>",
        "            <ambient>0.22 0.23 0.25 1</ambient>",
        "            <diffuse>0.30 0.31 0.34 1</diffuse>",
        "            <specular>0.05 0.05 0.05 1</specular>",
        "          </material>",
        "        </visual>",
        "      </link>",
        "    </model>",
        "",
        "    <!-- Center takeoff pad & 4 exit gate markers -->",
        '    <model name="maze_markers">',
        "      <static>true</static>",
        '      <link name="start_pad">',
        "        <pose>0 0 0.004 0 0 0</pose>",
        '        <visual name="v">',
        "          <geometry><cylinder><radius>1.8</radius><length>0.008</length></cylinder></geometry>",
        "          <material><ambient>0.15 0.45 0.75 1</ambient><diffuse>0.20 0.60 0.90 1</diffuse></material>",
        "        </visual>",
        "      </link>",
    ]

    for name, px, py in [
        ("exit_north", 0.0, exit_offset),
        ("exit_south", 0.0, -exit_offset),
        ("exit_east", exit_offset, 0.0),
        ("exit_west", -exit_offset, 0.0),
    ]:
        lines.extend([
            f'      <link name="{name}">',
            f"        <pose>{px:.2f} {py:.2f} 0.004 0 0 0</pose>",
            '        <visual name="v">',
            "          <geometry><box><size>3.0 3.0 0.008</size></box></geometry>",
            "          <material><ambient>0.15 0.65 0.25 1</ambient><diffuse>0.20 0.85 0.35 1</diffuse></material>",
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
        "      <direction>0.2 0.5 -0.85</direction>",
        "      <diffuse>0.92 0.92 0.90 1</diffuse>",
        "      <specular>0.25 0.25 0.25 1</specular>",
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
        '    <model name="maze_walls">',
        "      <static>true</static>",
    ])

    wall_idx = 0

    def add_box(link_name: str, x: float, y: float, z: float, sx: float, sy: float, sz: float, color: tuple[str, str]) -> None:
        amb, diff = color
        lines.extend([
            f'      <link name="{link_name}">',
            f"        <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose>",
            '        <collision name="c">',
            f"          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>",
            "        </collision>",
            '        <visual name="v">',
            f"          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>",
            "          <material>",
            f"            <ambient>{amb}</ambient>",
            f"            <diffuse>{diff}</diffuse>",
            "            <specular>0.15 0.15 0.15 1</specular>",
            "          </material>",
            "        </visual>",
            "      </link>",
        ])

    # Merge contiguous horizontal wall segments for cleaner physics
    for r in range(n + 1):
        y = -half + r * cell_size
        is_outer = r == 0 or r == n
        color = ("0.24 0.28 0.34 1", "0.35 0.42 0.50 1") if is_outer else ("0.32 0.34 0.38 1", "0.48 0.50 0.55 1")
        c = 0
        while c < n:
            if not h_walls[r][c]:
                c += 1
                continue
            start_c = c
            while c < n and h_walls[r][c]:
                c += 1
            seg_len = (c - start_c) * cell_size + wall_thickness
            cx = -half + (start_c + c) * 0.5 * cell_size
            add_box(f"wall_{wall_idx:03d}", cx, y, wall_height * 0.5, seg_len, wall_thickness, wall_height, color)
            wall_idx += 1

    # Merge contiguous vertical wall segments
    for c in range(n + 1):
        x = -half + c * cell_size
        is_outer = c == 0 or c == n
        color = ("0.24 0.28 0.34 1", "0.35 0.42 0.50 1") if is_outer else ("0.32 0.34 0.38 1", "0.48 0.50 0.55 1")
        r = 0
        while r < n:
            if not v_walls[r][c]:
                r += 1
                continue
            start_r = r
            while r < n and v_walls[r][c]:
                r += 1
            seg_len = (r - start_r) * cell_size + wall_thickness
            cy = -half + (start_r + r) * 0.5 * cell_size
            add_box(f"wall_{wall_idx:03d}", x, cy, wall_height * 0.5, wall_thickness, seg_len, wall_height, color)
            wall_idx += 1

    # Optional overhead arches inside corridors for 3D vertical obstacle avoidance
    arch_idx = 0
    mid = n // 2
    arch_color = ("0.55 0.25 0.15 1", "0.75 0.35 0.20 1")
    for r in range(1, n - 1):
        for c in range(1, n - 1):
            if r == mid and c == mid:
                continue
            if rng.random() < arch_prob:
                cx = -half + (c + 0.5) * cell_size
                cy = -half + (r + 0.5) * cell_size
                az = rng.uniform(3.2, max(3.6, wall_height - 2.0))
                add_box(f"arch_{arch_idx:03d}", cx, cy, az, cell_size - wall_thickness, 1.2, 1.8, arch_color)
                arch_idx += 1

    lines.extend(["    </model>", "  </world>", "</sdf>", ""])
    return "\n".join(lines), wall_idx, arch_idx


def main() -> None:
    script_dir = os.path.dirname(os.path.abspath(__file__))
    default_out = os.path.normpath(os.path.join(script_dir, "..", "worlds", "maze.sdf"))

    parser = argparse.ArgumentParser(description="Generate a 3D braided Gazebo Harmonic maze world.")
    parser.add_argument("--size", type=float, default=90.0, help="Maze side length in meters (default: 90)")
    parser.add_argument("--cell-size", type=float, default=6.0, help="Corridor cell spacing in meters (default: 6)")
    parser.add_argument("--wall-height", type=float, default=8.0, help="Wall height in meters (default: 8)")
    parser.add_argument("--wall-thickness", type=float, default=0.5, help="Wall thickness in meters (default: 0.5)")
    parser.add_argument("--braid-prob", type=float, default=0.25, help="Extra loop probability (default: 0.25)")
    parser.add_argument("--arch-prob", type=float, default=0.18, help="Overhead arch probability (default: 0.18)")
    parser.add_argument("--seed", type=int, default=42, help="RNG seed")
    parser.add_argument("--output", type=str, default=default_out, help="Output SDF path")
    args = parser.parse_args()

    sdf, nw, na = build_maze_sdf(
        args.size,
        args.cell_size,
        args.wall_height,
        args.wall_thickness,
        args.braid_prob,
        args.arch_prob,
        args.seed,
    )
    os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
    with open(args.output, "w", encoding="utf-8") as f:
        f.write(sdf)

    print(f"Generated maze ({nw} wall segments, {na} overhead arches) -> {args.output}")


if __name__ == "__main__":
    main()

