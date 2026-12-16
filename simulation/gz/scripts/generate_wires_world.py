#!/usr/bin/env python3
"""Generate a neat, pole-anchored parallel powerline & bundled thin-wire corridor for Gazebo Harmonic."""

from __future__ import annotations

import argparse
import math
import os
from dataclasses import dataclass


DEFAULT_OUTPUT = (
    "/home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws/src/SUPER/"
    "simulation/gz/worlds/wires.sdf"
)


@dataclass
class BoxPrim:
    name: str
    cx: float
    cy: float
    cz: float
    sx: float
    sy: float
    sz: float
    roll: float
    pitch: float
    yaw: float
    ambient: str
    diffuse: str
    collide: bool = True


@dataclass
class CylPrim:
    name: str
    cx: float
    cy: float
    cz: float
    radius: float
    length: float
    roll: float
    pitch: float
    yaw: float
    ambient: str
    diffuse: str
    collide: bool = True


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def make_segment_cylinder(
    name: str,
    p0: tuple[float, float, float],
    p1: tuple[float, float, float],
    radius_m: float,
    ambient: str,
    diffuse: str,
) -> CylPrim:
    x0, y0, z0 = p0
    x1, y1, z1 = p1
    dx, dy, dz = x1 - x0, y1 - y0, z1 - z0
    length = math.sqrt(dx * dx + dy * dy + dz * dz)
    if length < 1e-4:
        length = 1e-4
    ux, uy, uz = dx / length, dy / length, dz / length
    pitch = math.acos(clamp(uz, -1.0, 1.0))
    yaw = math.atan2(uy, ux) if (ux * ux + uy * uy) > 1e-10 else 0.0
    return CylPrim(
        name=name,
        cx=0.5 * (x0 + x1),
        cy=0.5 * (y0 + y1),
        cz=0.5 * (z0 + z1),
        radius=radius_m,
        length=length,
        roll=0.0,
        pitch=pitch,
        yaw=yaw,
        ambient=ambient,
        diffuse=diffuse,
        collide=True,
    )


class TidyWireCorridorBuilder:
    def __init__(
        self,
        length: float,
        width: float,
        bundle_size: int,
        min_diam_mm: float,
        max_diam_mm: float,
    ):
        self.length = length
        self.width = width
        self.bundle_size = max(2, bundle_size)
        self.min_diam_mm = min_diam_mm
        self.max_diam_mm = max_diam_mm

        self.half_street = min(5.5, max(4.5, width * 0.20))
        self.pole_y = min(6.5, max(5.8, width * 0.23))
        self.goal_x = length - 5.0

        self.pole_boxes: list[BoxPrim] = []
        self.pole_cyls: list[CylPrim] = []
        self.thick_cyls: list[CylPrim] = []
        self.thin_cyls: list[CylPrim] = []

        self.wire_spans = 0
        self.bundle_count = 0
        self.diameters_mm: list[float] = []
        self.main_xs: list[float] = []
        self.mid_xs: list[float] = []

    def wire_style(self, diam_mm: float) -> tuple[str, str]:
        if diam_mm >= 14.0:
            # Neat dark charcoal power cable
            return "0.14 0.14 0.16 1", "0.18 0.18 0.21 1"
        if diam_mm >= 9.0:
            # Neat dark insulated telecom / LV cable
            return "0.22 0.20 0.18 1", "0.30 0.27 0.24 1"
        if diam_mm >= 5.0:
            # High-visibility amber-yellow thin wire
            return "0.92 0.68 0.10 1", "0.96 0.75 0.12 1"
        # Ultra-thin (2.5 - 5 mm) bright safety orange-red wire
        return "0.92 0.20 0.12 1", "0.98 0.26 0.15 1"

    def add_catenary_wire(
        self,
        p0: tuple[float, float, float],
        p1: tuple[float, float, float],
        diam_mm: float,
        sag_m: float = 0.25,
        n_segs: int = 5,
    ) -> None:
        diam_mm = clamp(diam_mm, self.min_diam_mm, self.max_diam_mm)
        rad = (diam_mm / 1000.0) * 0.5
        amb, diff = self.wire_style(diam_mm)

        pts = []
        for k in range(n_segs + 1):
            t = k / n_segs
            x = p0[0] + t * (p1[0] - p0[0])
            y = p0[1] + t * (p1[1] - p0[1])
            z = max(0.35, p0[2] + t * (p1[2] - p0[2]) - 4.0 * sag_m * t * (1.0 - t))
            pts.append((x, y, z))

        target = self.thick_cyls if diam_mm >= 12.0 else self.thin_cyls
        idx = self.wire_spans
        for k in range(n_segs):
            target.append(make_segment_cylinder(f"w_{idx:04d}_{k}", pts[k], pts[k + 1], rad, amb, diff))
        self.wire_spans += 1
        self.diameters_mm.append(diam_mm)

    def add_parallel_bundle(
        self,
        p0: tuple[float, float, float],
        p1: tuple[float, float, float],
        diams_mm: list[float],
        sag_m: float = 0.22,
        n_segs: int = 4,
        spacing_h: float = 0.10,
        spacing_v: float = 0.09,
        layout: str = "stack_v",
    ) -> None:
        """Create a tidy parallel bundle of matched catenary wires."""
        n = len(diams_mm)
        if n == 0:
            return
        self.bundle_count += 1

        dx = p1[0] - p0[0]
        dy = p1[1] - p0[1]
        horiz_len = math.hypot(dx, dy)
        if horiz_len > 1e-6:
            # Lateral unit vector perpendicular to wire span in XY plane
            nx, ny = -dy / horiz_len, dx / horiz_len
        else:
            nx, ny = 1.0, 0.0

        for i, d_mm in enumerate(diams_mm):
            if layout == "row_h":
                off_h = (i - 0.5 * (n - 1)) * spacing_h
                off_v = 0.0
            elif layout == "grid_2xN":
                col = i % 2
                row = i // 2
                rows = math.ceil(n / 2)
                off_h = (col - 0.5) * spacing_h
                off_v = (row - 0.5 * (rows - 1)) * spacing_v
            else:  # stack_v (clean vertical ribbon of parallel cables)
                off_h = 0.0
                off_v = (i - 0.5 * (n - 1)) * spacing_v

            q0 = (p0[0] + nx * off_h, p0[1] + ny * off_h, p0[2] + off_v)
            q1 = (p1[0] + nx * off_h, p1[1] + ny * off_h, p1[2] + off_v)
            self.add_catenary_wire(q0, q1, d_mm, sag_m=sag_m, n_segs=n_segs)

    def build_poles(self) -> None:
        # Main concrete poles every 15 m from x = 10 to x <= length - 4
        x = 10.0
        while x <= self.length - 4.0:
            self.main_xs.append(x)
            x += 15.0
        self.mid_xs = [0.5 * (self.main_xs[i] + self.main_xs[i + 1]) for i in range(len(self.main_xs) - 1)]

        for idx, px in enumerate(self.main_xs):
            for side in (-1.0, 1.0):
                py = side * self.pole_y
                tag = int(side > 0)
                # Concrete main pole (8.2 m tall)
                self.pole_cyls.append(CylPrim(
                    f"mpole_{idx}_{tag}", px, py, 4.1, 0.14, 8.2,
                    0.0, 0.0, 0.0, "0.46 0.46 0.48 1", "0.58 0.58 0.60 1",
                ))
                # Steel crossarms at z = 2.6, 4.2, 6.2 m
                for cz, atag, alen in ((2.6, "lv", 1.3), (4.2, "tel", 1.4), (6.2, "hv", 1.7)):
                    self.pole_boxes.append(BoxPrim(
                        f"arm_{atag}_{idx}_{tag}", px, py, cz, 0.10, alen, 0.10,
                        0.0, 0.0, 0.0, "0.28 0.30 0.34 1", "0.38 0.41 0.45 1",
                    ))
                # Ceramic insulators on top HV crossarm
                for k, iy in enumerate((-0.55, 0.0, 0.55)):
                    self.pole_cyls.append(CylPrim(
                        f"ins_{idx}_{tag}_{k}", px, py + iy, 6.32, 0.045, 0.16,
                        0.0, 0.0, 0.0, "0.55 0.30 0.22 1", "0.68 0.38 0.28 1",
                    ))
                # Transformer on alternating main poles
                if idx % 2 == 0:
                    self.pole_boxes.append(BoxPrim(
                        f"xfmr_{idx}_{tag}", px, py - side * 0.28, 3.35, 0.42, 0.38, 0.58,
                        0.0, 0.0, 0.0, "0.32 0.36 0.38 1", "0.45 0.50 0.52 1",
                    ))
                # Outward guy wire keeping the street completely clear
                self.pole_cyls.append(make_segment_cylinder(
                    f"guy_{idx}_{tag}", (px, py, 5.4), (px, py + side * 3.0, 0.04),
                    0.009, "0.25 0.25 0.28 1", "0.32 0.32 0.36 1",
                ))

        # Intermediate steel utility posts (7.2 m tall) halfway between main poles
        for idx, px in enumerate(self.mid_xs):
            for side in (-1.0, 1.0):
                py = side * self.pole_y
                tag = int(side > 0)
                self.pole_cyls.append(CylPrim(
                    f"ipole_{idx}_{tag}", px, py, 3.6, 0.10, 7.2,
                    0.0, 0.0, 0.0, "0.36 0.38 0.40 1", "0.46 0.48 0.52 1",
                ))
                for cz, atag in ((2.9, "lo"), (5.8, "hi")):
                    self.pole_boxes.append(BoxPrim(
                        f"iarm_{atag}_{idx}_{tag}", px, py, cz, 0.08, 1.0, 0.08,
                        0.0, 0.0, 0.0, "0.28 0.30 0.34 1", "0.38 0.41 0.45 1",
                    ))

    def build_longitudinal_lines(self) -> None:
        """Connect consecutive main poles along both sides of the road with tidy parallel bundles."""
        for i in range(len(self.main_xs) - 1):
            x0, x1 = self.main_xs[i], self.main_xs[i + 1]
            for side in (-1.0, 1.0):
                py = side * self.pole_y
                # 1. Top 3-phase HV power lines (3 parallel cables on insulators)
                for iy in (-0.55, 0.0, 0.55):
                    self.add_catenary_wire((x0, py + iy, 6.40), (x1, py + iy, 6.40), 18.0, sag_m=0.45, n_segs=5)
                # 2. Mid tidy telecom bundle (bundle_size parallel cables, 2xN grid)
                tel_diams = [12.0 + 2.0 * (k % 2) for k in range(self.bundle_size)]
                self.add_parallel_bundle(
                    (x0, py - side * 0.25, 4.20),
                    (x1, py - side * 0.25, 4.20),
                    tel_diams,
                    sag_m=0.48,
                    n_segs=5,
                    spacing_h=0.10,
                    spacing_v=0.09,
                    layout="grid_2xN",
                )
                # 3. Lower LV service pair
                self.add_parallel_bundle(
                    (x0, py - side * 0.15, 2.60),
                    (x1, py - side * 0.15, 2.60),
                    [10.0, 10.0],
                    sag_m=0.32,
                    n_segs=5,
                    spacing_h=0.12,
                    layout="row_h",
                )

    def build_transverse_bundles(self) -> None:
        """Build 10 undulating pole-to-pole powerline/telecom gates forcing dramatic 3D up/down/tilted flight."""
        b = self.bundle_size
        py = self.pole_y

        power_diams = [16.0 - 1.5 * (k % 3) for k in range(b)]
        telecom_diams = [12.0, 10.0, 10.0, 8.0, 8.0][:b]
        thin_high_diams = [clamp(d, self.min_diam_mm, self.max_diam_mm) for d in [2.5, 4.0, 6.0, 8.0, 11.0][:b]]
        thin_low_diams = [clamp(d, self.min_diam_mm, self.max_diam_mm) for d in [6.0, 8.0, 10.0, 11.0][:b]]

        # 10 stations at x = [10, 17.5, 25, 32.5, 40, 47.5, 55, 62.5, 70, 77.5] (last main pole at 85 stays open above goal pad)
        stations = sorted(self.main_xs[:-1] + self.mid_xs)
        gates = [
            "LOW",        # x = 10.0: open 0.0..2.4 m
            "HIGH",       # x = 17.5: open 3.2..5.6 m (climb!)
            "SLOPE_LR",   # x = 25.0: tilted L-high / R-low window
            "LOW",        # x = 32.5: open 0.0..2.4 m (dive!)
            "MID",        # x = 40.0: open 2.0..4.4 m (rise to mid!)
            "HIGH",       # x = 47.5: open 3.3..5.7 m (climb higher!)
            "SLOPE_RL",   # x = 55.0: tilted L-low / R-high window
            "THIN_LOW",   # x = 62.5: open 0.0..2.4 m (dive under thin amber/orange arrays!)
            "THIN_HIGH",  # x = 70.0: open 3.2..5.6 m (climb over 2.5mm/4mm/6mm/11mm arrays!)
            "THIN_LOW",   # x = 77.5: open 0.0..2.5 m (dive cleanly toward goal pad (85, 0)!)
        ]

        for idx, sx in enumerate(stations):
            mode = gates[idx % len(gates)]
            is_thin = mode.startswith("THIN_")
            d_hi = thin_high_diams if is_thin else power_diams
            d_lo = thin_low_diams if is_thin else telecom_diams

            if mode in ("LOW", "THIN_LOW"):
                z_start = 2.65 if mode == "LOW" else 2.75
                for k, z_lvl in enumerate((z_start, z_start + 1.15, z_start + 2.30, z_start + 3.45, z_start + 4.45)):
                    diams = d_hi if k < 2 else power_diams
                    self.add_parallel_bundle(
                        (sx, -py, z_lvl), (sx, py, z_lvl),
                        diams, sag_m=0.16 if is_thin else 0.20, n_segs=4,
                        spacing_h=0.10, spacing_v=0.09, layout="grid_2xN",
                    )
            elif mode in ("HIGH", "THIN_HIGH"):
                # Block low & mid-low (z = 0.95, 1.95, 2.95) and top canopy (z = 5.95, 6.95), open 3.2..5.6 m
                for k, z_lvl in enumerate((0.95, 1.95, 2.95)):
                    diams = d_hi if (is_thin and k >= 1) else d_lo
                    self.add_parallel_bundle(
                        (sx, -py, z_lvl), (sx, py, z_lvl),
                        diams, sag_m=0.12 if is_thin else 0.18, n_segs=4,
                        spacing_h=0.10, spacing_v=0.09, layout="stack_v",
                    )
                for z_top in (5.95, 6.95):
                    self.add_parallel_bundle(
                        (sx, -py, z_top), (sx, py, z_top),
                        power_diams, sag_m=0.22, n_segs=4,
                        spacing_h=0.22, layout="row_h",
                    )
            elif mode == "MID":
                # Block below (z = 0.95, 1.80) and above (z = 4.65, 5.80, 6.90), open 2.0..4.4 m
                for z_low in (0.95, 1.80):
                    self.add_parallel_bundle(
                        (sx, -py, z_low), (sx, py, z_low),
                        power_diams, sag_m=0.15, n_segs=4,
                        spacing_h=0.10, spacing_v=0.08, layout="grid_2xN",
                    )
                for z_top in (4.65, 5.80, 6.90):
                    self.add_parallel_bundle(
                        (sx, -py, z_top), (sx, py, z_top),
                        telecom_diams, sag_m=0.22, n_segs=4,
                        spacing_h=0.12, spacing_v=0.09, layout="grid_2xN",
                    )
            elif mode in ("SLOPE_LR", "SLOPE_RL"):
                # Sloped 2.3 m window across the road: tilt L->R or R->L
                low_pairs = [(1.45, 0.65), (2.60, 1.00)]
                high_pairs = [(4.90, 3.30), (6.05, 4.45), (7.10, 5.75)]
                if mode == "SLOPE_RL":
                    low_pairs = [(b, a) for a, b in low_pairs]
                    high_pairs = [(b, a) for a, b in high_pairs]
                for zL, zR in low_pairs:
                    self.add_parallel_bundle(
                        (sx, -py, zL), (sx, py, zR),
                        telecom_diams, sag_m=0.12, n_segs=4,
                        spacing_v=0.09, layout="stack_v",
                    )
                for zL, zR in high_pairs:
                    self.add_parallel_bundle(
                        (sx, -py, zL), (sx, py, zR),
                        power_diams, sag_m=0.18, n_segs=4,
                        spacing_h=0.12, spacing_v=0.09, layout="grid_2xN",
                    )

    def _box_xml(self, b: BoxPrim, indent: str = "        ") -> str:
        col = ""
        if b.collide:
            col = (
                f"{indent}<collision name=\"{b.name}_col\">\n"
                f"{indent}  <pose>{b.cx:.4f} {b.cy:.4f} {b.cz:.4f} {b.roll:.5f} {b.pitch:.5f} {b.yaw:.5f}</pose>\n"
                f"{indent}  <geometry><box><size>{b.sx:.4f} {b.sy:.4f} {b.sz:.4f}</size></box></geometry>\n"
                f"{indent}</collision>\n"
            )
        vis = (
            f"{indent}<visual name=\"{b.name}_vis\">\n"
            f"{indent}  <pose>{b.cx:.4f} {b.cy:.4f} {b.cz:.4f} {b.roll:.5f} {b.pitch:.5f} {b.yaw:.5f}</pose>\n"
            f"{indent}  <geometry><box><size>{b.sx:.4f} {b.sy:.4f} {b.sz:.4f}</size></box></geometry>\n"
            f"{indent}  <material><ambient>{b.ambient}</ambient><diffuse>{b.diffuse}</diffuse></material>\n"
            f"{indent}</visual>\n"
        )
        return col + vis

    def _cyl_xml(self, c: CylPrim, indent: str = "        ") -> str:
        col = ""
        if c.collide:
            col = (
                f"{indent}<collision name=\"{c.name}_col\">\n"
                f"{indent}  <pose>{c.cx:.4f} {c.cy:.4f} {c.cz:.4f} {c.roll:.5f} {c.pitch:.5f} {c.yaw:.5f}</pose>\n"
                f"{indent}  <geometry><cylinder><radius>{c.radius:.6f}</radius><length>{c.length:.4f}</length></cylinder></geometry>\n"
                f"{indent}</collision>\n"
            )
        vis = (
            f"{indent}<visual name=\"{c.name}_vis\">\n"
            f"{indent}  <pose>{c.cx:.4f} {c.cy:.4f} {c.cz:.4f} {c.roll:.5f} {c.pitch:.5f} {c.yaw:.5f}</pose>\n"
            f"{indent}  <geometry><cylinder><radius>{c.radius:.6f}</radius><length>{c.length:.4f}</length></cylinder></geometry>\n"
            f"{indent}  <material><ambient>{c.ambient}</ambient><diffuse>{c.diffuse}</diffuse></material>\n"
            f"{indent}</visual>\n"
        )
        return col + vis

    def to_sdf(self) -> str:
        road_len = self.length + 30.0
        road_cx = self.length * 0.5 - 2.0
        road_w = self.half_street * 2.0

        road_boxes: list[BoxPrim] = [
            BoxPrim("asphalt_road", road_cx, 0.0, 0.005, road_len, road_w, 0.01,
                    0.0, 0.0, 0.0, "0.18 0.19 0.21 1", "0.24 0.25 0.28 1", collide=False),
            BoxPrim("sidewalk_left", road_cx, self.half_street + 1.4, 0.04, road_len, 2.8, 0.08,
                    0.0, 0.0, 0.0, "0.48 0.48 0.46 1", "0.62 0.62 0.59 1", collide=True),
            BoxPrim("sidewalk_right", road_cx, -(self.half_street + 1.4), 0.04, road_len, 2.8, 0.08,
                    0.0, 0.0, 0.0, "0.48 0.48 0.46 1", "0.62 0.62 0.59 1", collide=True),
        ]
        x_dash = 4.0
        dash_idx = 0
        while x_dash < self.goal_x - 3.0:
            road_boxes.append(BoxPrim(
                f"dash_{dash_idx}", x_dash, 0.0, 0.012, 2.2, 0.18, 0.004,
                0.0, 0.0, 0.0, "0.85 0.72 0.15 1", "0.95 0.82 0.20 1", collide=False,
            ))
            x_dash += 5.0
            dash_idx += 1

        pad_cyls = [
            CylPrim("start_pad", 0.0, 0.0, 0.015, 1.4, 0.02, 0.0, 0.0, 0.0,
                    "0.12 0.65 0.25 1", "0.15 0.85 0.30 1", collide=False),
            CylPrim("goal_pad", self.goal_x, 0.0, 0.015, 1.8, 0.02, 0.0, 0.0, 0.0,
                    "0.85 0.20 0.15 1", "0.95 0.28 0.18 1", collide=False),
        ]

        parts = [f"""<?xml version="1.0" encoding="UTF-8"?>
<sdf version="1.9">
  <world name="wires">
    <physics type="ode">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type="adiabatic"/>
    <scene>
      <grid>false</grid>
      <ambient>0.55 0.55 0.55 1</ambient>
      <background>0.72 0.83 0.94 1</background>
      <shadows>false</shadows>
    </scene>
    <light name="sunUTC" type="directional">
      <pose>40 -20 100 0 0 0</pose>
      <cast_shadows>false</cast_shadows>
      <intensity>1.0</intensity>
      <direction>0.2 0.45 -0.87</direction>
      <diffuse>0.92 0.92 0.90 1</diffuse>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <pose>{road_cx:.2f} 0 0 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>220 140</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>220 140</size></plane></geometry>
          <material><ambient>0.26 0.34 0.22 1</ambient><diffuse>0.33 0.44 0.27 1</diffuse></material>
        </visual>
      </link>
    </model>
    <model name="road_and_pads">
      <static>true</static>
      <link name="link">
"""]
        parts.extend(self._box_xml(b) for b in road_boxes)
        parts.extend(self._cyl_xml(c) for c in pad_cyls)
        parts.append("""      </link>
    </model>
    <model name="utility_poles">
      <static>true</static>
      <link name="link">
""")
        parts.extend(self._box_xml(b) for b in self.pole_boxes)
        parts.extend(self._cyl_xml(c) for c in self.pole_cyls)
        parts.append("""      </link>
    </model>
    <model name="cables_thick">
      <static>true</static>
      <link name="link">
""")
        parts.extend(self._cyl_xml(c) for c in self.thick_cyls)
        parts.append("""      </link>
    </model>
    <model name="cables_thin">
      <static>true</static>
      <link name="link">
""")
        parts.extend(self._cyl_xml(c) for c in self.thin_cyls)
        parts.append("""      </link>
    </model>
  </world>
</sdf>
""")
        return "".join(parts)


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Generate neat bundled powerline & thin-wire corridor world.")
    p.add_argument("--length", type=float, default=90.0, help="Corridor length along +X (m)")
    p.add_argument("--width", type=float, default=28.0, help="Corridor total width (m)")
    p.add_argument("--bundle-size", type=int, default=4, help="Parallel wires per bundle (default: 4)")
    p.add_argument("--min-diameter-mm", type=float, default=2.5, help="Minimum wire diameter (mm)")
    p.add_argument("--max-diameter-mm", type=float, default=22.0, help="Maximum cable diameter (mm)")
    p.add_argument("--seed", type=int, default=42, help="Seed (kept for CLI compatibility)")
    p.add_argument("--output", type=str, default=DEFAULT_OUTPUT, help="Output SDF file path")
    return p.parse_args()


def main() -> None:
    args = parse_args()
    builder = TidyWireCorridorBuilder(
        length=args.length,
        width=args.width,
        bundle_size=args.bundle_size,
        min_diam_mm=args.min_diameter_mm,
        max_diam_mm=args.max_diameter_mm,
    )
    builder.build_poles()
    builder.build_longitudinal_lines()
    builder.build_transverse_bundles()
    sdf_text = builder.to_sdf()

    os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
    with open(args.output, "w", encoding="utf-8") as f:
        f.write(sdf_text)

    total_segs = len(builder.thick_cyls) + len(builder.thin_cyls)
    ultra_thin = sum(1 for d in builder.diameters_mm if d <= 5.0)
    thin_mid = sum(1 for d in builder.diameters_mm if 5.0 < d < 12.0)
    thick = sum(1 for d in builder.diameters_mm if d >= 12.0)
    print(f"Generated tidy bundled wire world: {args.output}")
    print(f"  Corridor: {args.length:.1f} x {args.width:.1f} m | Goal pad: ({builder.goal_x:.1f}, 0.0)")
    print(f"  Poles: {len(builder.main_xs) * 2} main + {len(builder.mid_xs) * 2} intermediate")
    print(f"  Parallel bundles: {builder.bundle_count} | Individual wires: {builder.wire_spans} ({total_segs} segments)")
    print(f"  Diameters: <=5mm={ultra_thin}, 5-12mm={thin_mid}, >=12mm={thick} "
          f"(range {min(builder.diameters_mm):.1f}..{max(builder.diameters_mm):.1f} mm)")


if __name__ == "__main__":
    main()
