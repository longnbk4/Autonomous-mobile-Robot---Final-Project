# AMR Mini — Autonomous Mobile Robot

> Thiết kế và phát triển robot tự hành vi sai (differential-drive AMR) phục vụ vận chuyển hàng hóa trong kho / nhà xưởng, sử dụng **ROS 2**, **SLAM** và **Nav2**. Đồ án tốt nghiệp.

![ROS 2](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros)
![Nav2](https://img.shields.io/badge/Navigation-Nav2-blue)
![SLAM](https://img.shields.io/badge/SLAM-slam__toolbox-green)

## Tổng quan robot

![Tổng quan robot AMR Mini](assets/tong_quan_robot.png)

## Giới thiệu

AMR Mini là robot tự hành 2 bánh vi sai, có khả năng tự xây dựng bản đồ, định vị và di chuyển đến các điểm đích một cách tự động, tránh vật cản. Robot được điều khiển và giám sát qua giao diện web.

## Tính năng

- Xây dựng bản đồ môi trường bằng SLAM
- Định vị và điều hướng tự động với Nav2
- Tránh vật cản và dừng an toàn khi có va chạm
- Di chuyển theo lộ trình nhiều điểm
- Giao diện web điều khiển và giám sát, dùng được trên điện thoại

## Mạch điều khiển (PCB)

![Thiết kế PCB mạch điều khiển](assets/pcb_dieu_khien.png)

## Cách chạy

```bash
# Điều khiển tay (teleop)
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# Quét bản đồ (SLAM)
ros2 launch atlas_slam slam.launch.py

# Điều hướng tự động (Nav2)
ros2 launch atlas_slam navigation.launch.py map:=<đường_dẫn_bản_đồ>.yaml
```

## Kết quả

| Kết quả 1 | Kết quả 2 |
|---|---|
| ![Kết quả 1](assets/ket_qua_1.png) | ![Kết quả 2](assets/ket_qua_2.png) |

## Công nghệ

ROS 2 · Nav2 · slam_toolbox · AMCL · robot_localization (EKF) · YDLidar X3 · ESP32 · Raspberry Pi · Python · C++

## Giấy phép

Apache-2.0. Các thư viện bên thứ ba giữ nguyên giấy phép gốc.

## Tác giả

- GitHub: [@longnbk4](https://github.com/longnbk4)
