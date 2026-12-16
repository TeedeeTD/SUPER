# Hướng dẫn Chạy lại & Trực quan hóa Kết quả Bài báo SUPER

Tài liệu tham chiếu các lệnh thực thi thực tế để tự chạy lại, kiểm chứng và trực quan hóa kết quả của bài báo **SUPER** (*Safety-assured high-speed navigation for MAVs*, *Science Robotics* 2025) trên máy trạm này (Ubuntu 22.04 + ROS 2 Humble + Gazebo Harmonic).

> **Lưu ý cô lập môi trường:** Nếu trên máy đang có một phiên ROS 2 hoặc Gazebo khác đang mở, hãy đóng phiên cũ hoặc đặt thêm `export ROS_DOMAIN_ID=15` và `export GZ_PARTITION=super_manual` ở các terminal chạy lệnh để tránh xung đột topic.

---

## 1. Chạy trực quan giống bài báo nhất (`perfect_drone_sim` + RViz2)

Chế độ này sử dụng bộ mô phỏng động học gốc của tác giả (`perfect_drone_sim` + `marsim_render` CPU/OpenGL được build trực tiếp trong `src/SUPER`) giống với cấu hình tạo **Fig. 6** và **Movie S1**:

```bash
cd /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

# Tùy chọn cô lập nếu đang chạy song song với phiên khác:
# export ROS_DOMAIN_ID=15

# High-speed benchmark (đỉnh ~25 m/s, mặc định mở RViz2)
ros2 launch mission_planner benchmark_high_speed.launch.py

# Hoặc Dense benchmark (môi trường rừng dày)
ros2 launch mission_planner benchmark_dense.launch.py

# Chạy headless (tắt RViz2): thêm rviz:=false
```

**Quan sát trên RViz2:**
- Mặc định mở cấu hình `fpv.rviz` (góc nhìn FPV bám theo drone `yunque-M.dae` xuyên bản đồ rừng `random_map_24_6635.pcd` dài `110 m`).
- Sau `3 giây`, `waypoint_mission` tự gửi đích cách `100 m` để drone bay ở tốc độ trung bình `~15.5 m/s` (đỉnh tới `25 m/s`).
- Trên RViz2 hiển thị đồng thời điểm quét LiDAR, ROG-Map, khối đa diện an toàn (SFC), `ExpTraj` và `BackupTraj`.
- Để đổi góc nhìn, chọn **File → Open Config** trong RViz2 tới `src/SUPER/mars_uav_sim/perfect_drone_sim/rviz2/` (`top_down.rviz` hoặc `benchmark.rviz`).

---

## 2. Chạy trực quan 3D trong Gazebo Harmonic + RViz2 (Camera Follow mặc định)

Gói `super_gz_sim` mặc định sử dụng **bộ điều khiển On-Manifold MPC (`controller:=ommpc`)** nhận trực tiếp đa thức `/planning_cmd/poly_traj` từ `super_planner`, và **BẬT camera follow** trên cả Gazebo GUI (`/gui/track`) và RViz2 (`Target Frame: base_link`).

- **Chuyển đổi bộ điều khiển để so sánh A/B:** mặc định `controller:=ommpc`; thêm `controller:=se3` (hoặc `CONTROLLER=se3`) nếu muốn dùng bộ điều khiển SE(3) PD.
- **Tắt follow (giống `PX4_GZ_NO_FOLLOW=1`):** thêm `NO_FOLLOW=1` trước lệnh hoặc thêm `no_follow:=1`.
- **Chỉnh góc camera follow:** dùng `FOLLOW_OFFSET_X=-3.5 FOLLOW_OFFSET_Y=-3.5 FOLLOW_OFFSET_Z=2.5` (hoặc `follow_offset_x:=... follow_offset_y:=... follow_offset_z:=...`).

**Lệnh chạy nhanh OMMPC (mặc định) & đối chứng SE(3):**
```bash
cd /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

# Mặc định dùng OMMPC (base chuẩn bài báo)
GZ_PARTITION=super_gui ros2 launch super_gz_sim super_gz_sim.launch.py world:=suite_a_medium_s1 max_vel:=10

# Bay 20 m/s trong rừng F4 với OMMPC
GZ_PARTITION=super_gui ros2 launch super_gz_sim super_gz_sim.launch.py world:=F4_forest_s80_d003 max_vel:=20

# Bay dây điện 10 m/s với OMMPC
GZ_PARTITION=super_gui ros2 launch super_gz_sim super_gz_sim.launch.py world:=wires max_vel:=10

# Chuyển về SE(3) để so sánh A/B
GZ_PARTITION=super_gui ros2 launch super_gz_sim super_gz_sim.launch.py world:=wires max_vel:=10 controller:=se3
```

### A. Map rừng 3D `110×20 m` cây thẳng + cây xiên theo Fig. 6 (mục tiêu `100 m`)

Cả 9 world phân tầng mật độ đã được tích hợp vào `simulation/gz/worlds/` kèm auto-spawn `(0.0, -50.0)` trong [world_spawns.yaml](gz/worlds/world_spawns.yaml):
- Rừng thưa: `suite_a_sparse_s1`, `suite_a_sparse_s2`, `suite_a_sparse_s3`
- Rừng trung bình: `suite_a_medium_s1`, `suite_a_medium_s2`, `suite_a_medium_s3`
- Rừng dày (`640` thân cây): `suite_a_dense_s1`, `suite_a_dense_s2`, `suite_a_dense_s3`

**Terminal 1 (mở Gazebo GUI + RViz2 + SUPER):**
```bash
cd /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export GZ_PARTITION=super_paper_vis

ros2 launch super_gz_sim super_gz_sim.launch.py world:=suite_a_medium_s1 max_vel:=10
```

**Terminal 2 (chờ drone cất cánh hover tại `z = 1.5 m`, rồi gửi đích `100 m` phía trước):**
```bash
source /opt/ros/humble/setup.bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: 'world'}, pose: {position: {x: 0.0, y: 50.0, z: 1.5}, orientation: {w: 1.0}}}"
```
*(Hoặc nhấn phím `G` trên RViz2 để chọn điểm đích trực tiếp bằng chuột.)*

### B. Map hành lang dây điện bó song song (`world:=wires`) & Map 1 sợi Fig. 5

1. **Map hành lang dây điện gọn theo bó (`world:=wires`):** dài `90 m`, `16` cột chính (cách đều `11 m`) với `66` bó dây song song (`278` sợi `2.5–18.0 mm`, chia `7` cổng nhấp nhô và màn dây mảnh ở cuối tuyến):

- **Terminal 1:**
```bash
cd /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export GZ_PARTITION=super_paper_vis
ros2 launch super_gz_sim super_gz_sim.launch.py world:=wires
```
- **Terminal 2 (bay xuyên mạng dây từ `(0, 0)` đến bãi đích `(85, 0)`):**
```bash
source /opt/ros/humble/setup.bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: 'world'}, pose: {position: {x: 85.0, y: 0.0, z: 2.0}, orientation: {w: 1.0}}}"
```

2. **Các map đơn sợi chuẩn Fig. 5 trong `simulation/gz/worlds/` (tự spawn tại `(0.0, -4.0)`):**
- `suite_b_wire_30mm` (`30 mm`)
- `suite_b_wire_20mm` (`20 mm`)
- `suite_b_wire_11mm` (`11 mm`)
- `suite_b_wire_2p5mm` (`2.5 mm`)

**Terminal 1 (ví dụ dây `2.5 mm`):**
```bash
cd /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export GZ_PARTITION=super_paper_vis

ros2 launch super_gz_sim super_gz_sim.launch.py world:=suite_b_wire_2p5mm max_vel:=2.5
```

**Terminal 2 (bay xuyên qua vị trí treo dây tại `y = 0, z = 1.5 m`):**
```bash
source /opt/ros/humble/setup.bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: 'world'}, pose: {position: {x: 0.0, y: 4.0, z: 1.5}, orientation: {w: 1.0}}}"
```

### C. Map hành lang vật cản động Fig. 2F (`world:=suite_c_moving_boxes`)

Map kiểm chứng cơ chế xóa voxel quá hạn `t_hit` (`temporal_decay:=true`, tự spawn tại `(0.0, 0.0)`):

- **Terminal 1:**
```bash
cd /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export GZ_PARTITION=super_paper_vis

ros2 launch super_gz_sim super_gz_sim.launch.py world:=suite_c_moving_boxes temporal_decay:=true decay_time:=1.5
```
- **Terminal 2 (gửi đích cuối hành lang `(22, 0, 1.5)`):**
```bash
source /opt/ros/humble/setup.bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: 'world'}, pose: {position: {x: 22.0, y: 0.0, z: 1.5}, orientation: {w: 1.0}}}"
```
- **Lưu ý:** Trong `suite_c_moving_boxes.sdf`, 3 khối `mo_gate`, `mo_cross_1`, `mo_cross_2` đứng yên lúc khởi động và được dịch chuyển động thông qua `gz service /world/suite_c_moving_boxes/set_pose` (hoặc dùng trực tiếp script tự động `verify_runs/gazebo/scripts/run_suite_c.py`).

---

## 3. Chạy kiểm chứng nhanh độc lập (Spot-Checks, ~1–2 phút/lệnh)

Các script này tự cô lập trên `ROS_DOMAIN_ID=33` và `GZ_PARTITION=super_verify`, tự kiểm tra va chạm hình học và tự dọn tiến trình sau khi chạy xong:

```bash
# 1. Spot-check Native (official_high_speed + fig6_forest_T6p5_s0_v12)
python3 /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws/verify_runs/verification/spotcheck_native.py
```

```bash
# 2. Spot-check Gazebo 6-DOF rừng trung bình (v_max = 9 m/s)
source /opt/ros/humble/setup.bash
source /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws/install/setup.bash
python3 /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws/verify_runs/verification/spotcheck_gz.py

# 3. Spot-check Gazebo tránh dây mảnh 2.5 mm
python3 /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws/verify_runs/verification/spotcheck_gz_wire.py
```

---

## 4. Chạy lại toàn bộ bộ Benchmark tự động (Headless)

### A. Bộ Benchmark Native (`perfect_drone_sim` + CPU `MarsimRender`, `ROS_DOMAIN_ID=11`)

```bash
# Chạy 6 lượt cấu hình chính thức (static_high_speed + static_dense, ~2–3 phút)
python3 /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws/verify_runs/native/scripts/run_native_benchmark.py --suite official

# Chạy toàn bộ 78 lượt (6 official + 6 mật độ × 3 seed × {3, 6, 12, 18} m/s, ~45–50 phút)
# Có thể thêm --resume nếu muốn chạy tiếp từ phần còn dở
python3 /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws/verify_runs/native/scripts/run_native_benchmark.py --suite all --velocities 3 6 12 18 --seeds 3

# Tổng hợp lại các bảng CSV/JSON sau khi chạy xong
python3 /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws/verify_runs/native/scripts/summarize_native_results.py
```

### B. Bộ Benchmark Vật lý Gazebo Harmonic 6-DOF (`ROS_DOMAIN_ID=22`, `GZ_PARTITION=super_gz`)

```bash
source /opt/ros/humble/setup.bash
source /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws/install/setup.bash

# Suite A: 61 lượt rừng 3D 110×20 m (~25–30 phút)
python3 /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws/verify_runs/gazebo/scripts/run_suite_a.py

# Suite B: Dây mảnh (30/20/11/2.5 mm) + rừng/đô thị/mê cung/khe hẹp (~8–10 phút)
python3 /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws/verify_runs/gazebo/scripts/run_suite_b.py

# Suite C: Vật cản động (raycasting=false vs raycasting=true, ~4–5 phút)
python3 /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws/verify_runs/gazebo/scripts/run_suite_c.py

# Tổng hợp toàn bộ số liệu Gazebo
python3 /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws/verify_runs/gazebo/scripts/aggregate_results.py
```

---

## 5. Xem báo cáo & Vẽ lại 4 biểu đồ so sánh

```bash
# Vẽ lại 4 biểu đồ PNG 300 DPI từ dữ liệu CSV/JSON đã thu thập
python3 /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws/verify_runs/figures/generate_figures.py

# Mở nhanh 4 biểu đồ trên trình xem ảnh
xdg-open /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws/verify_runs/figures/fig1_safety_success_by_density.png \
         /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws/verify_runs/figures/fig2_speed_and_tracking_vs_vmax.png \
         /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws/verify_runs/figures/fig3_compute_latency_breakdown.png \
         /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws/verify_runs/figures/fig4_gazebo_special_suites.png
```

### Tài liệu tham chiếu đi kèm
- Báo cáo tổng hợp & đối chiếu định lượng: [SUPER_VERIFICATION_REPORT.md](../../../verify_runs/SUPER_VERIFICATION_REPORT.md)
- Đặc tả tham số & tuyên bố từ bài báo: [paper_claims_spec.md](../../../verify_runs/paper_claims_spec.md)
- Báo cáo kiểm toán độc lập & sai khác mã nguồn: [audit_report.md](../../../verify_runs/verification/audit_report.md)
- Kiểm kê công cụ & thư viện mô phỏng trên máy: [machine_sim_inventory.md](../../../verify_runs/native/machine_sim_inventory.md)
- Hướng dẫn chạy các bản đồ (`forest`, `city`, `maze`, `wires`, `suite_*`, 43 map): [RUN_GUIDE.md](RUN_GUIDE.md)
