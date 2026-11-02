#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ROS2 node: cầu nối serial dùng CHUNG 1 cổng USB cho cả 2 chiều với ESP32
chạy firmware src/diff_tune_PID (giao thức text, 1 lệnh / dòng, kết thúc '\n').

  - Pi -> ESP32:
      `P,<0|1>`           bật/tắt PID (tham số use_pid, mặc định 0). Firmware khởi
                          động với PID BẬT + gains = 0 (xe đứng im) nên phải gửi
                          lại mỗi khi (re)connect hoặc ESP32 báo READY.
                          P,0: ESP32 quy RPM -> PWM tuyến tính (RPM/450*255).
      `K,<kp>,<ki>,<kd>`  gains PID - chỉ gửi khi use_pid=True.
      `V,<left>,<right>`  setpoint RPM có dấu, từ `/wheel_rpm_cmd` (kinematic.py).
                          ESP32 tự dừng nếu > 500ms không nhận lệnh nào.
      `S`                 dừng ngay, gửi khi node tắt.
  - ESP32 -> Pi:
      `D,<t_ms>,<sp_l>,<meas_l>,<pwm_l>,<sp_r>,<meas_r>,<pwm_r>` (50Hz) ->
                          publish RPM đo được trên `/wheel_rpm` (WheelRpm).
      `READY,...`         ESP32 vừa khởi động lại -> gửi lại P (và K).
      `OK,P,..`/`OK,K,...` ESP32 xác nhận đã nhận chế độ PID / gains.
      `IMU,...`           (nếu firmware có IMU) -> `sensor_msgs/Imu` trên `/imu/data`.

CHỈ được có một node mở serial_port này. Nếu 2 process cùng mở một device thì
byte đọc về sẽ bị chia ngẫu nhiên giữa 2 process và hỏng cả 2 luồng.
"""
import math
import sys
import time

import rclpy
from rclpy.lifecycle import LifecycleNode
from rclpy.lifecycle import TransitionCallbackReturn
import serial

from sensor_msgs.msg import Imu
from a3_driver.msg import WheelRpm


class SerialBridgeNode(LifecycleNode):
    def __init__(self):
        super().__init__('serial_bridge_node')
        self.get_logger().warn("ROS 2 Node serial_bridge_node Initialized!")
        self.killnode = 0

        self.declare_parameters('', [
            ('serial_port', "/dev/ttyACM0"),
            ('baudrate', 115200),
            ('reconnect_interval', 1.5),
            ('imu_frame_id', 'imu_link'),
            # phương sai (variance) mặc định cho các trường IMU - chỉnh lại sau
            # khi đã đánh giá độ nhiễu thực tế của cảm biến
            ('orientation_stddev', 0.02),
            ('angular_velocity_stddev', 0.02),
            ('linear_acceleration_stddev', 0.05),
            # False (mặc định): ESP32 quy đổi tuyến tính RPM -> PWM, không dùng PID.
            # True: dùng PID trên ESP32 với kp/ki/kd bên dưới (tune bằng
            # diff_tune_PID/tools/web/pid_tuner.html); gains = 0 -> xe KHÔNG chạy.
            ('use_pid', False),
            ('kp', 0.0),
            ('ki', 0.0),
            ('kd', 0.0),
        ])

        self.PORT = self.get_parameter("serial_port").value
        self.BAUDRATE = self.get_parameter("baudrate").value
        self.reconnect_interval = float(self.get_parameter('reconnect_interval').value)
        self.imu_frame_id = self.get_parameter('imu_frame_id').value
        self.kp = float(self.get_parameter('kp').value)
        self.ki = float(self.get_parameter('ki').value)
        self.kd = float(self.get_parameter('kd').value)
        self.use_pid = bool(self.get_parameter('use_pid').value)
        if self.use_pid and self.kp == 0.0 and self.ki == 0.0 and self.kd == 0.0:
            self.get_logger().error(
                "[PID] kp=ki=kd=0 với use_pid=True -> ESP32 sẽ ra PWM 0, xe không chạy. "
                "Set tham số kp/ki/kd (đã tune) hoặc use_pid:=False.")

        ori_var = float(self.get_parameter('orientation_stddev').value) ** 2
        ang_var = float(self.get_parameter('angular_velocity_stddev').value) ** 2
        acc_var = float(self.get_parameter('linear_acceleration_stddev').value) ** 2
        self.orientation_cov = [ori_var, 0.0, 0.0, 0.0, ori_var, 0.0, 0.0, 0.0, ori_var]
        self.angular_velocity_cov = [ang_var, 0.0, 0.0, 0.0, ang_var, 0.0, 0.0, 0.0, ang_var]
        self.linear_acceleration_cov = [acc_var, 0.0, 0.0, 0.0, acc_var, 0.0, 0.0, 0.0, acc_var]

        # -- Subscriber lệnh động cơ / Publisher IMU + RPM đo
        self.pub_imu = self.create_publisher(Imu, '/imu/data', 10)
        self.pub_wheel_rpm = self.create_publisher(WheelRpm, '/wheel_rpm', 10)
        self.sub_wheel_rpm_cmd = self.create_subscription(
            WheelRpm,
            '/wheel_rpm_cmd',
            self.callback_wheel_rpm_cmd,
            10
        )

        self.ser = None
        self.rx_buf = bytearray()
        self.last_cal_log = 0.0
        self.last_reconnect_attempt = time.time()
        # Gửi lại P/K cho tới khi ESP32 xác nhận (lệnh đầu tiên sau khi mở cổng
        # có thể rơi mất nếu ESP32 đang reset do DTR/USB CDC).
        self.config_acked = False
        self.last_config_send = 0.0
        self.connect_serial()

        # Đọc + ghi serial đều non-blocking trong timer trên cùng 1 thread, để
        # tránh cần khóa (lock) giữa đọc và ghi trên cùng một cổng.
        self.create_timer(0.005, self.poll_serial)
        self.reconnect_timer = self.create_timer(0.2, self.maybe_reconnect)

    def connect_serial(self):
        try:
            self.ser = serial.Serial(self.PORT, self.BAUDRATE, timeout=0)
            self.get_logger().info(f"[Serial] Connected to {self.PORT} baudrate {self.BAUDRATE}")
            self.config_acked = False
            self.send_config()
        except serial.SerialException as e:
            self.get_logger().warn(f"[Serial] Failed to open port {self.PORT}: {e}")
            self.ser = None

    def maybe_reconnect(self):
        if self.ser is None or not self.ser.is_open:
            now = time.time()
            if now - self.last_reconnect_attempt > self.reconnect_interval:
                self.last_reconnect_attempt = now
                self.connect_serial()
        elif not self.config_acked and time.time() - self.last_config_send > 1.0:
            self.send_config()
        if self.killnode:
            sys.exit(0)

    def on_shutdown(self, state):
        self.write_line('S')
        self.killnode = 1
        self.get_logger().warn("Shutting down! Exiting program...")
        return TransitionCallbackReturn.SUCCESS

    # ---- Pi -> ESP32: lệnh text ----
    def write_line(self, line: str):
        if self.ser is None or not self.ser.is_open:
            return
        try:
            self.ser.write((line + '\n').encode('ascii'))
        except Exception as e:
            self.get_logger().warn(f"[Serial] Write failed: {e}")
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    def send_config(self):
        self.last_config_send = time.time()
        self.write_line(f'P,{1 if self.use_pid else 0}')
        if self.use_pid:
            self.write_line(f'K,{self.kp:.4f},{self.ki:.4f},{self.kd:.4f}')

    def callback_wheel_rpm_cmd(self, data):
        self.write_line(f'V,{data.left:.2f},{data.right:.2f}')

    # ---- ESP32 -> Pi: đọc dòng text ----
    def poll_serial(self):
        if self.ser is None or not self.ser.is_open:
            return

        try:
            n = self.ser.in_waiting
            if n:
                self.rx_buf += self.ser.read(n)
        except (serial.SerialException, OSError) as e:
            self.get_logger().warn(f"[Serial] Read error: {e}")
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
            return

        while b'\n' in self.rx_buf:
            line, _, self.rx_buf = self.rx_buf.partition(b'\n')
            text = line.decode('ascii', errors='ignore').strip()
            if text:
                self.handle_line(text)

        # Phòng trường hợp nhận toàn rác không có '\n', tránh rx_buf phình vô hạn
        if len(self.rx_buf) > 4096:
            self.rx_buf.clear()

    def handle_line(self, line: str):
        if line.startswith('D,'):
            self.handle_feedback(line)
            return
        if line.startswith('READY'):
            self.get_logger().warn(f'[ESP32] {line} - ESP32 khởi động lại, gửi lại cấu hình P/K')
            self.config_acked = False
            self.send_config()
            return
        if line.startswith('OK,'):
            # use_pid=False chỉ cần OK,P; use_pid=True chờ OK,K (gửi sau P)
            if line.startswith('OK,K,' if self.use_pid else 'OK,P,'):
                self.config_acked = True
            self.get_logger().info(f'[ESP32] {line}')
            return
        if not line.startswith('IMU,'):
            return  # dòng debug/log khác từ ESP32, bỏ qua

        fields = line.split(',')
        if len(fields) != 15:
            self.get_logger().warn(f'[IMU] Malformed line, expected 15 fields, got {len(fields)}: {line}')
            return

        try:
            (qw, qx, qy, qz,
             gx, gy, gz,
             ax, ay, az,
             cal_sys, cal_gyro, cal_accel, cal_mag) = (float(f) for f in fields[1:])
        except ValueError:
            self.get_logger().warn(f'[IMU] Failed to parse line: {line}')
            return

        # float() chấp nhận "nan"/"inf" mà không raise -- dây serial nhiễu (dễ xảy ra
        # khi động cơ kéo tải thật, gần dây BTS7960) có thể lọt qua parse ở trên thành
        # NaN/Inf hoặc quaternion vô nghĩa. Khác với ValueError, NaN/Inf KHÔNG bị EKF tự
        # phát hiện (so sánh với NaN luôn ra False) -- 1 mẫu lọt qua là đủ đầu độc vĩnh
        # viễn state của EKF (đứng yên từ đó, không tự phục hồi). Chặn ở nguồn tại đây.
        values = (qw, qx, qy, qz, gx, gy, gz, ax, ay, az, cal_sys, cal_gyro, cal_accel, cal_mag)
        if not all(math.isfinite(v) for v in values):
            self.get_logger().warn(f'[IMU] Non-finite value (NaN/Inf), dropping line: {line}')
            return

        quat_norm = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
        if not math.isclose(quat_norm, 1.0, abs_tol=0.1):
            self.get_logger().warn(
                f'[IMU] Quaternion norm {quat_norm:.3f} far from 1.0, dropping line: {line}')
            return

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.imu_frame_id

        msg.orientation.w = qw
        msg.orientation.x = qx
        msg.orientation.y = qy
        msg.orientation.z = qz
        msg.orientation_covariance = self.orientation_cov

        msg.angular_velocity.x = gx
        msg.angular_velocity.y = gy
        msg.angular_velocity.z = gz
        msg.angular_velocity_covariance = self.angular_velocity_cov

        msg.linear_acceleration.x = ax
        msg.linear_acceleration.y = ay
        msg.linear_acceleration.z = az
        msg.linear_acceleration_covariance = self.linear_acceleration_cov

        self.pub_imu.publish(msg)

        # Cảnh báo định kỳ nếu IMU chưa hiệu chuẩn xong
        now = time.time()
        if now - self.last_cal_log > 10.0:
            self.last_cal_log = now
            if min(cal_sys, cal_gyro, cal_accel, cal_mag) < 3:
                self.get_logger().warn(
                    f'[IMU] Calibration sys={int(cal_sys)} gyro={int(cal_gyro)} '
                    f'accel={int(cal_accel)} mag={int(cal_mag)} (3=full)')

    def handle_feedback(self, line: str):
        # D,<t_ms>,<sp_left>,<meas_left>,<pwm_left>,<sp_right>,<meas_right>,<pwm_right>
        fields = line.split(',')
        if len(fields) != 8:
            return
        try:
            meas_left = float(fields[3])
            meas_right = float(fields[6])
        except ValueError:
            return
        if not (math.isfinite(meas_left) and math.isfinite(meas_right)):
            return
        msg = WheelRpm()
        msg.left = meas_left
        msg.right = meas_right
        self.pub_wheel_rpm.publish(msg)

    def destroy_node(self):
        self.write_line('S')
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        super().destroy_node()


def main():
    rclpy.init()
    node = SerialBridgeNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        print('Program stopped')


if __name__ == '__main__':
    main()
