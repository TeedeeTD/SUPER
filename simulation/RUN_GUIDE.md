# Hướng dẫn chạy mô phỏng SUPER (ROS 2 Humble + Gazebo Harmonic)

## Map 1: Rừng 3D (`forest`)

### 1. Khởi chạy mô phỏng (Gazebo Harmonic + RViz2 + SUPER)
```bash
cd /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch super_gz_sim super_gz_sim.launch.py world:=forest
```
- Chạy không giao diện (headless): thêm `headless:=true rviz:=false`.

### 2. Cất cánh & Gửi điểm đích bay tránh vật cản
1. Sau khi khởi chạy, drone tự cất cánh và giữ độ cao hover tại `z = 1.5 m`.
2. Trên **RViz2**, nhấn phím `G` (**2D Goal Pose**) và kéo chuột để chọn vị trí đích (topic `/goal_pose`), hoặc gửi trực tiếp qua terminal:
```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: 'world'}, pose: {position: {x: 25.0, y: 10.0, z: 1.8}, orientation: {w: 1.0}}}"
```

### 3. Tùy biến kích thước / mật độ rừng (nếu muốn)
```bash
python3 /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws/src/SUPER/simulation/gz/scripts/generate_forest_world.py \
  --size 200 --ground-size 500 --trees 220 --min-spacing 7.5 --clearing-radius 7.5 --seed 42
```
- `--size`: cạnh vùng trồng cây (`m`, chia đều quanh gốc tọa độ).
- `--ground-size`: kích thước mặt đất `ground_plane` (`m`, nên lớn hơn `--size`).
- `--trees`: số lượng cây mục tiêu (`Oak Tree` + `Pine Tree`).
- `--min-spacing`: khoảng cách tối thiểu giữa 2 gốc cây (`m`).
- `--clearing-radius`: bán kính khoảng trống cất cánh tại `(0, 0)` (`m`).
- `--seed`: seed ngẫu nhiên để đổi bố cục cây.

## Map 2: Đô thị nhà cao ốc (`city`)

### 1. Khởi chạy mô phỏng
```bash
cd /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch super_gz_sim super_gz_sim.launch.py world:=city
```
- Chạy không giao diện (headless): thêm `headless:=true rviz:=false`.

### 2. Gửi điểm đích bay xuyên hẻm phố / cầu vượt trên không
Sau khi drone hover tại `z = 1.5 m`, nhấn `G` (**2D Goal Pose**) trên **RViz2** hoặc chạy:
```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: 'world'}, pose: {position: {x: 36.0, y: 18.0, z: 2.0}, orientation: {w: 1.0}}}"
```

### 3. Tùy biến độ cao / mật độ cao ốc (nếu muốn)
```bash
python3 /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws/src/SUPER/simulation/gz/scripts/generate_city_world.py \
  --size 240 --cell-size 18 --street-width 5.5 --min-height 16 --max-height 65 --skybridge-prob 0.18
```

## Map 3: Mê cung 3D (`maze`)

### 1. Khởi chạy mô phỏng
```bash
cd /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch super_gz_sim super_gz_sim.launch.py world:=maze
```
- Drone cất cánh ở tâm `(0, 0)` (bãi tròn xanh) giữa mê cung `90×90 m`, tường cao `8 m`, 4 cổng thoát xanh lá nằm tại `(0, ±46.5)` và `(±46.5, 0)`.

### 2. Gửi điểm đích ra cổng thoát mê cung
```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: 'world'}, pose: {position: {x: 46.5, y: 0.0, z: 1.5}, orientation: {w: 1.0}}}"
```

### 3. Sinh lại mê cung mới (nếu muốn)
```bash
python3 /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws/src/SUPER/simulation/gz/scripts/generate_maze_world.py \
  --size 90 --cell-size 6.0 --wall-height 8.0 --braid-prob 0.25 --arch-prob 0.18 --seed 42
```

## Map 4: Hành lang dây điện bó song song (`wires`)

Hành lang dài `90 m` gồm `16` cột chính (cách đều `11 m`) với `66` bó dây song song gọn gàng (`278` sợi dây võng catenary `2.5–18.0 mm`, chia `7` cổng nhấp nhô vượt trên/chui dưới/cửa sổ nghiêng và màn dây mảnh `2.5–11 mm` ở cuối tuyến):

### 1. Khởi chạy mô phỏng
```bash
cd /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch super_gz_sim super_gz_sim.launch.py world:=wires
```

### 2. Gửi điểm đích bay xuyên hành lang dây đến bãi đích đỏ `(85, 0)`
```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: 'world'}, pose: {position: {x: 85.0, y: 0.0, z: 2.0}, orientation: {w: 1.0}}}"
```

### 3. Tùy biến số sợi trong mỗi bó / đường kính dây (nếu muốn)
```bash
python3 /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws/src/SUPER/simulation/gz/scripts/generate_wires_world.py \
  --length 90 --width 28 --bundle-size 4 --min-diameter-mm 2.5 --max-diameter-mm 22.0
```

## Map 5: Bộ 14 map kiểm chứng bài báo SUPER (`suite_a_*`, `suite_b_*`, `suite_c_*`)

Toàn bộ 14 world kiểm chứng định lượng bài báo đã nằm sẵn trong `simulation/gz/worlds/` và tự động chọn tọa độ spawn an toàn từ `world_spawns.yaml`.

| Nhóm | Các map (`world:=...`) | Auto-spawn `(x, y)` | Đích mẫu `/goal_pose` | Mô tả |
| --- | --- | --- | --- | --- |
| **Fig. 6 — Rừng trụ thẳng + cây xiên 3D (`9` map)** | `suite_a_sparse_s1..s3`, `suite_a_medium_s1..s3`, `suite_a_dense_s1..s3` | `(0.0, -50.0)` | `(0.0, 50.0, 1.5)` | Hành lang `110×20 m` với 3 mức mật độ thân cây thẳng & nghiêng |
| **Fig. 5 — Dây mảnh đơn sợi (`4` map)** | `suite_b_wire_30mm`, `suite_b_wire_20mm`, `suite_b_wire_11mm`, `suite_b_wire_2p5mm` | `(0.0, -4.0)` | `(0.0, 4.0, 1.5)` | Dây treo ngang ở `y = 0, z = 1.5 m`, đường kính `2.5–30 mm` |
| **Fig. 2F — Vật cản động (`1` map)** | `suite_c_moving_boxes` | `(0.0, 0.0)` | `(22.0, 0.0, 1.5)` | Hành lang có 3 khối `mo_*` (đứng yên cho đến khi điều khiển dịch chuyển) |

### Lệnh chạy nhanh từng nhóm
```bash
# 1. Rừng trụ thẳng + cây xiên 3D (Fig. 6, tự spawn tại (0, -50))
ros2 launch super_gz_sim super_gz_sim.launch.py world:=suite_a_medium_s1 max_vel:=10
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: 'world'}, pose: {position: {x: 0.0, y: 50.0, z: 1.5}, orientation: {w: 1.0}}}"

# 2. Dây mảnh đơn sợi 2.5 mm (Fig. 5, tự spawn tại (0, -4))
ros2 launch super_gz_sim super_gz_sim.launch.py world:=suite_b_wire_2p5mm max_vel:=2.5
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: 'world'}, pose: {position: {x: 0.0, y: 4.0, z: 1.5}, orientation: {w: 1.0}}}"

# 3. Hành lang vật cản động (Fig. 2F, bật temporal_decay t_hit)
ros2 launch super_gz_sim super_gz_sim.launch.py world:=suite_c_moving_boxes temporal_decay:=true decay_time:=1.5
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: 'world'}, pose: {position: {x: 22.0, y: 0.0, z: 1.5}, orientation: {w: 1.0}}}"
```
- **Lưu ý với `suite_c_moving_boxes`:** 3 khối `mo_gate`, `mo_cross_1`, `mo_cross_2` đứng yên lúc khởi động; để tạo chuyển động thực tế hãy gửi lệnh qua `gz service /world/suite_c_moving_boxes/set_pose` hoặc chạy kịch bản tự động `verify_runs/gazebo/scripts/run_suite_c.py`.
- Xem chi tiết quy trình tái lập toàn bộ kết quả & benchmark bài báo tại [HUONG_DAN_CHAY_LAI_BAI_BAO.md](HUONG_DAN_CHAY_LAI_BAI_BAO.md).

## Map 6+: Bộ 43 map từ `mertgulerx/world-collection`

Tất cả 43 world đã được tích hợp sẵn vào `simulation/gz/worlds/` và launch file tự động chọn điểm spawn an toàn từ `world_spawns.yaml` (không bị kẹt tường tại `(0, 0)`):

```bash
ros2 launch super_gz_sim super_gz_sim.launch.py world:=<TEN_WORLD>
```

| Nhóm | Các map nổi bật (`world:=...`) | Mô tả |
| --- | --- | --- |
| **Cơ bản (`3` map)** | `default`, `pillars`, `walls` | Sân trống `default`, bãi trụ `pillars`, và phòng tường ngăn `walls` |
| **F1 — Mê cung (`8` map)** | `F1_maze_s08_braid50_kr`, `F1_maze_s08_braid50_rb`, `F1_maze_s08_perfect_kr`, `F1_maze_s08_perfect_rb`, `F1_maze_s14_braid50_kr`, `F1_maze_s14_braid50_rb`, `F1_maze_s14_perfect_kr`, `F1_maze_s14_perfect_rb` | Mê cung 8×8 và 14×14 (hành lang 2.0–2.2 m, perfect hoặc có vòng lặp braid 50%) |
| **F2 — Văn phòng (`8` map)** | `F2_office_f30x20_r08_d1`, `F2_office_f30x20_r08_d2`, `F2_office_f30x20_r20_d1`, `F2_office_f30x20_r20_d2`, `F2_office_f50x30_r08_d1`, `F2_office_f50x30_r08_d2`, `F2_office_f50x30_r20_d1`, `F2_office_f50x30_r20_d2` | Văn phòng `30×20 m` và `50×30 m`, 8–20 phòng, cửa 1.2 m |
| **F3 — Kệ kho (`5` map)** | `F3_aisles_h30x20_a150_x1`, `F3_aisles_h30x20_a150_x3`, `F3_aisles_h30x20_a300_x1`, `F3_aisles_h30x20_a300_x3`, `F3_aisles_h60x40_a300_x1` | Lối đi kho hàng `30×20 m` và `60×40 m`, rộng `1.5–3.0 m` |
| **F4 — Rừng có tường (`3` map)** | `F4_forest_s40_d003`, `F4_forest_s80_d001`, `F4_forest_s80_d003` | Rừng thân cột `40×40 m` và `80×80 m` |
| **F5 — Đô thị (`1` map)** | `F5_urban_w06_b15` | Khối nhà đô thị đường 6 m |
| **LS — Siêu lớn (`1` map)** | `LS1_gargantua` | Map khám phá khổng lồ (~243,701 m²) |
| **RP — Thực tế (`3` map)** | `RP1_aces3_austin`, `RP2_industrial_warehouse`, `RP3_santa_maria_del_mar` | Tòa nhà ACES3, nhà kho công nghiệp, khu phố Barcelona |
| **P & MO (`4` map)** | `P1_racetrack_office`, `P2_lobby_wing`, `MO1_office_strip_moving`, `MO2_warehouse_moving` | Đường đua văn phòng, sảnh, nhà kho |
| **SC — Thử thách (`10` map)** | `SC1_square_loop`, `SC2a_narrow_passage_1m2`, `SC2b_narrow_passage_2m0`, `SC3_dead_end_comb`, `SC4_office_strip`, `SC5_nested_pockets`, `SC6_open_hall`, `SC7a_clutter_field_low`, `SC7b_clutter_field_high`, `SC8_zigzag` | 10 bài test chuyên biệt (vòng lặp, khe hẹp 1.2 m, ngõ cụt, bãi vật cản, zigzag) |

### 4. Tùy chọn Camera Follow (`NO_FOLLOW`, giống `PX4_GZ_NO_FOLLOW`)
- **Mặc định (Follow BẬT):** Cả Gazebo GUI và RViz2 tự động bám theo `super_uav`.
- **Tắt follow (`NO_FOLLOW=1`):**
```bash
NO_FOLLOW=1 ros2 launch super_gz_sim super_gz_sim.launch.py world:=forest
# hoặc truyền qua launch arg:
ros2 launch super_gz_sim super_gz_sim.launch.py world:=forest no_follow:=1
```
- **Chỉnh góc nhìn camera follow (tuỳ chọn):** `FOLLOW_OFFSET_X=-3.0 FOLLOW_OFFSET_Y=-3.0 FOLLOW_OFFSET_Z=2.5` (hoặc `follow_offset_x:=-3.0 follow_offset_y:=-3.0 follow_offset_z:=2.5`).

### 5. Tùy chỉnh tốc độ bay tối đa (`MAX_VEL` / `max_vel`, mặc định `5.0 m/s`)
- Chấp nhận giá trị trong `[0.5, 25.0]` m/s; khi `max_vel > 5.0` tự động mở rộng giới hạn gia tốc/tilt (`max_tilt_deg`), horizon và `rog_map.map_size`:
```bash
MAX_VEL=20 ros2 launch super_gz_sim super_gz_sim.launch.py world:=forest
# hoặc: ros2 launch super_gz_sim super_gz_sim.launch.py world:=forest max_vel:=20
```

### 6. Chọn bộ điều khiển bám quỹ đạo (`controller:=ommpc` mặc định hoặc `controller:=se3`)
- **Mặc định (`controller:=ommpc`):** Bộ On-Manifold MPC (`ommpc_controller_node`, giải QP qua OSQP) nhận trực tiếp đa thức dự đoán `/planning_cmd/poly_traj` từ `super_planner`.
- **Đối chứng SE(3) (`controller:=se3`):** Dùng `se3_controller_node` để so sánh A/B:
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

### 7. Chạy qua PX4 SITL + MAVROS (`super_px4_sim.launch.py`, vòng trong IMU 250 Hz trên PX4)
OMMPC (`output_mode:=px4_mavros`) đồng bộ tham số SUPER `280 mm` lên PX4, tự chuyển `OFFBOARD` + `ARM`, và gửi `(body_rate, thrust)` qua `/mavros/setpoint_raw/attitude` xuống vòng vận tốc góc 250 Hz của PX4 SITL (không cần sửa mã nguồn `src_code_PX4/PX4`):
```bash
cd /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

# Cách 1: Chạy trọn gói 1 lệnh (Gazebo + PX4 SITL + MAVROS + SUPER + OMMPC + RViz2)
GZ_PARTITION=super_px4 ros2 launch super_gz_sim super_px4_sim.launch.py world:=default max_vel:=10
GZ_PARTITION=super_px4 ros2 launch super_gz_sim super_px4_sim.launch.py world:=suite_a_medium_s1 max_vel:=10
GZ_PARTITION=super_px4 ros2 launch super_gz_sim super_px4_sim.launch.py world:=default max_vel:=20

# Cách 2: Tách terminal MAVROS giống src_precland_demo (giữ MAVROS chạy liên tục)
# Terminal A: ros2 launch mavros px4.launch fcu_url:=udp://:14540@127.0.0.1:14580
# Terminal B: GZ_PARTITION=super_px4 ros2 launch super_gz_sim super_px4_sim.launch.py world:=suite_a_medium_s1 max_vel:=10 launch_mavros:=false
```
*(Đợi `/mavros/state` báo `connected: true`, `armed: true`, `mode: OFFBOARD` và drone cất cánh lên `z = 1.5 m`, sau đó nhấn `G` trên RViz2 hoặc publish `/goal_pose` như bình thường.)*

### 8. Chế độ vật cản động (`t_hit` temporal decay trong ROG-Map)
- Khi gặp vật cản di động, bật cơ chế tự xóa voxel quá hạn $t_c - t_{hit} \ge t_d$:
```bash
ros2 launch super_gz_sim super_gz_sim.launch.py world:=<TEN_WORLD> temporal_decay:=true decay_time:=2.0
```

### 9. Chạy benchmark gốc không qua Gazebo (`perfect_drone_sim` + `marsim_render` CPU/OpenGL)
```bash
ros2 launch mission_planner benchmark_high_speed.launch.py
ros2 launch mission_planner benchmark_dense.launch.py
# Chạy headless (tắt RViz2): thêm rviz:=false
```

### 10. Build lại khi sửa code C++
```bash
cd /home/teedee/4_TEST_UAV_SIM_CONTROL/SUPER_ws
source /opt/ros/humble/setup.bash
colcon build --base-paths src --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```
*(Dùng `--base-paths src` để tránh trùng tên package nếu trong `SUPER_ws` có thư mục `verify_runs/`.)*
