# a3_description

URDF/xacro cho robot **A3**: diff-drive 2 tầng, 2 bánh chủ động JGA25 + 2 bánh đỡ
bi (trước/sau) + YDLidar X3. Chỉ dùng hình khối cơ bản (box / cylinder / sphere),
**không dùng mesh**.

```bash
ros2 launch a3_description display.launch.py      # RViz + slider quay bánh
ros2 launch a3_description gazebo.launch.py       # Gazebo Classic 11
```

## Cây link

```
base_footprint                 (mặt đất, z = 0)
└── base_link                  (tâm trục 2 bánh, z = 0.034) — tầng dưới + 4 trụ đỡ
    ├── top_plate_link         fixed,      z = 0.090
    ├── left_wheel_link        continuous, y = +0.0655, axis 0 1 0
    ├── right_wheel_link       continuous, y = -0.0655, axis 0 1 0
    ├── front_caster_link      fixed,      x = +0.085 (tâm bi, chạm đất)
    ├── rear_caster_link       fixed,      x = -0.085
    └── laser_link             fixed,      x = +0.068, z = 0.180
```

`base_link` đặt tại tâm trục 2 bánh để công thức động học vi sai và odometry
dùng trực tiếp, không cần bù offset.

## Thông số (`urdf/common.xacro`)

| Thông số | Giá trị |
|---|---|
| Bánh chủ động | Ø 68 mm, dày 27 mm |
| Khoảng cách 2 tâm bánh (`wheel_separation`) | 131 mm |
| Tầng dưới (dài × rộng × cao) | 240 × 190 × 40 mm, có 2 hốc bánh dài 80 mm |
| Tầng trên | 240 × 190 × 15 mm, tâm cao 90 mm so với `base_link` |
| Bánh đỡ bi | Ø 24 mm, x = ±85 mm |
| LiDAR (YDLidar X3) | Ø 70 × 45 mm trên đế vuông 70 × 70 mm (tự thu nhỏ nếu không đủ chỗ tới mép). Tâm lidar (ở đầu xe): trước tâm xe 68 mm, trên mặt tầng 1 140 mm → (68, 0, 180) mm so với `base_link`, `lidar_yaw` = 0 |

Sửa kích thước ở `common.xacro` là toàn bộ mô hình (kể cả plugin diff_drive
Gazebo) cập nhật theo. Bánh đỡ tự hạ xuống chạm đất theo `wheel_radius`.

Khi đổi `wheel_radius` / `wheel_separation`, nhớ đổi cả `r_banh` /
`wheel_separation` trong `a3_driver/scripts/kinematic.py`.

Khối lượng (`chassis_mass`, `plate_mass`, `wheel_mass`, `caster_mass`,
`lidar_mass`) đang là ước lượng. Hãy cân thực tế rồi sửa. Tensor quán tính tự
tính theo khối đặc đồng chất qua các macro `box_inertia` / `cylinder_inertia` /
`sphere_inertia`.

## LiDAR

`laser_link` là `frame_id` của `/scan`, khớp với `lidar_frame_id` trong
`a3_bringup`. Nếu lidar lắp quay ngược (robot đi thẳng mà scan trên RViz trôi
ngược chiều hoặc xoay 180°), đổi `lidar_yaw` thành `3.1415926536`. Vạch cam trên
đầu lidar trong RViz đánh dấu hướng +X của lidar.
