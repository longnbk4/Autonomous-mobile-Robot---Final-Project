#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""cmd_vel -> động học vi sai -> setpoint 2 bánh gửi xuống ESP32 (/wheel_rpm_cmd).

ESP32 (firmware diff_tune_PID, chạy P,0 = không PID) đổi setpoint thẳng ra PWM:
    PWM = setpoint / esp32_rpm_limit * 255          (esp32_rpm_limit = RPM_SETPOINT_LIMIT)
không bù vùng chết của motor, nên lệnh nhỏ (vd 0.2 m/s -> PWM ~32) không đủ để
bánh quay. Node này tự bù: RPM bánh mong muốn -> PWM mong muốn
    PWM = pwm_start + |rpm| / motor_rpm_max * (255 - pwm_start)
rồi quy ngược PWM đó ra setpoint theo đúng công thức của ESP32. Vì vậy
/wheel_rpm_cmd là "setpoint cho ESP32", KHÔNG phải RPM bánh thật.

r_banh / wheel_separation lấy từ URDF nếu có tham số robot_description
(bringup_pi.launch.py truyền vào, cùng xacro với robot_state_publisher): bán kính
= cylinder của left_wheel_link, khoảng cách = |y(left_wheel_joint) -
y(right_wheel_joint)|. Không có URDF thì dùng giá trị tham số r_banh /
wheel_separation.

Chỉnh lúc đang chạy (không cần restart):
    ros2 param set /kinematic pwm_start 120
    ros2 param set /kinematic motor_rpm_max 350
"""
import sys
import time
import xml.etree.ElementTree as ET
from math import pi as PI

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.lifecycle import LifecycleNode
from rclpy.lifecycle import TransitionCallbackReturn
from geometry_msgs.msg import Twist           # Thư viện ROS để nhận lệnh vận tốc
from a3_driver.msg import WheelRpm

PWM_MAX = 255


class ControlMotorByKinematic(LifecycleNode):
    def __init__(self):
        super().__init__('kinematic')
        self.get_logger().info("ROS 2 Node Initialized!")
        self.killnode = 0

        self.declare_parameters(
            namespace='',
            parameters=[
                # ESP32 (diff_tune_PID) cập nhật motor 50Hz, gửi lệnh nhanh hơn không có ích
                ('rate', 50),
                ('enb_debug', 0),
                # URDF đã xacro (chuỗi XML). Có thì r_banh / wheel_separation lấy từ đây.
                ('robot_description', ''),
                ('left_wheel_joint', 'left_wheel_joint'),
                ('right_wheel_joint', 'right_wheel_joint'),
                # dự phòng khi không có robot_description: bánh Ø68mm, 2 tâm bánh 131mm
                # (khớp wheel_radius / wheel_separation trong a3_description/urdf/common.xacro)
                ('r_banh', 0.034),
                ('wheel_separation', 0.131),
                # RPM thật của bánh khi PWM = 255 (đặt trên sàn, có tải). JGA25 400RPM
                # không tải -> có tải thấp hơn. Cũng là giới hạn RPM bánh: vượt quá thì
                # cả 2 bánh bị co lại CÙNG TỈ LỆ (giữ đúng bán kính cua).
                ('motor_rpm_max', 400.0),
                # PWM nhỏ nhất để bánh bắt đầu quay khi robot đặt trên sàn. Thử thực tế:
                # 0.9 m/s (PWM ~143) chạy được, quay 10 rad/s (PWM ~104) không quay.
                ('pwm_start', 140),
                # phải khớp RPM_SETPOINT_LIMIT trong diff_tune_PID/src/main.cpp
                ('esp32_rpm_limit', 450.0),
                # hệ số nhân cho vận tốc góc (dùng để tăng tốc quay tại chỗ)
                ('omega_scale', 1.0),
                # vùng chết: bỏ qua các lệnh cmd_vel quá nhỏ
                ('deadband_linear', 0.01),
                ('deadband_angular', 0.01),
                # nếu không nhận cmd_vel mới trong khoảng thời gian này (s) thì dừng xe
                ('stop_timeout', 0.5),
            ]
        )

        self.rate = self.get_parameter('rate').value
        self.load_params()
        self.load_wheel_geometry_from_urdf()
        self.add_on_set_parameters_callback(self.on_set_parameters)

        # Đăng ký callback để nhận lệnh vận tốc từ topic /cmd_vel
        self.subscription = self.create_subscription(Twist, '/cmd_vel', self.cmdVel_callback, 10)
        self.data_cmdVel = Twist()
        self.is_cmdVel = 0
        self.time_cmdVel_recv = time.time()

        # setpoint 2 bánh -> serial_bridge_node gửi "V,<l>,<r>" xuống ESP32
        self.pub_wheel_rpm = self.create_publisher(WheelRpm, '/wheel_rpm_cmd', 10)
        self.data_wheel_rpm = WheelRpm()

        self.timer = self.create_timer(1 / self.rate, self.run)

    def load_params(self, overrides=None):
        p = {n: self.get_parameter(n).value for n in (
            'enb_debug', 'r_banh', 'wheel_separation', 'motor_rpm_max', 'pwm_start',
            'esp32_rpm_limit', 'omega_scale', 'deadband_linear', 'deadband_angular',
            'stop_timeout')}
        p.update(overrides or {})
        self.enb_debug = int(p['enb_debug'])
        self.r_banh = float(p['r_banh'])
        self.wheel_separation = float(p['wheel_separation'])
        self.motor_rpm_max = float(p['motor_rpm_max'])
        self.pwm_start = int(p['pwm_start'])
        self.esp32_rpm_limit = float(p['esp32_rpm_limit'])
        self.omega_scale = float(p['omega_scale'])
        self.deadband_linear = float(p['deadband_linear'])
        self.deadband_angular = float(p['deadband_angular'])
        self.stop_timeout = float(p['stop_timeout'])

    def load_wheel_geometry_from_urdf(self):
        urdf = self.get_parameter('robot_description').value
        if not urdf:
            self.get_logger().warn(
                f'Không có robot_description -> dùng tham số r_banh={self.r_banh} '
                f'wheel_separation={self.wheel_separation}')
            return
        left_name = self.get_parameter('left_wheel_joint').value
        right_name = self.get_parameter('right_wheel_joint').value
        try:
            root = ET.fromstring(urdf)
            joints = {j.get('name'): j for j in root.findall('joint')}
            links = {l.get('name'): l for l in root.findall('link')}
            y = {}
            for name in (left_name, right_name):
                xyz = joints[name].find('origin').get('xyz').split()
                y[name] = float(xyz[1])
            wheel_link = links[joints[left_name].find('child').get('link')]
            cyl = wheel_link.find('collision/geometry/cylinder')
            if cyl is None:
                cyl = wheel_link.find('visual/geometry/cylinder')
            radius = float(cyl.get('radius'))
        except (ET.ParseError, KeyError, AttributeError, TypeError, ValueError) as e:
            self.get_logger().error(
                f'Không đọc được kích thước bánh từ URDF ({e!r}) -> dùng tham số '
                f'r_banh={self.r_banh} wheel_separation={self.wheel_separation}')
            return
        self.r_banh = radius
        self.wheel_separation = abs(y[left_name] - y[right_name])
        self.get_logger().info(
            f'Kích thước bánh từ URDF: r_banh={self.r_banh:.4f} m, '
            f'wheel_separation={self.wheel_separation:.4f} m')

    def on_set_parameters(self, params):
        overrides = {prm.name: prm.value for prm in params}
        if overrides.get('motor_rpm_max', 1.0) <= 0 or overrides.get('esp32_rpm_limit', 1.0) <= 0:
            return SetParametersResult(successful=False, reason='motor_rpm_max / esp32_rpm_limit phải > 0')
        if not 0 <= overrides.get('pwm_start', 0) < PWM_MAX:
            return SetParametersResult(successful=False, reason='pwm_start phải trong [0, 254]')
        geometry = (self.r_banh, self.wheel_separation)
        self.load_params(overrides)
        if 'r_banh' not in overrides and 'wheel_separation' not in overrides:
            # giữ kích thước đã lấy từ URDF, load_params() chỉ đọc lại tham số
            self.r_banh, self.wheel_separation = geometry
        self.get_logger().info(
            f'pwm_start={self.pwm_start} motor_rpm_max={self.motor_rpm_max:.0f} '
            f'omega_scale={self.omega_scale}')
        return SetParametersResult(successful=True)

    def on_shutdown(self, state):
        self.killnode = 1
        self.get_logger().warn("Shutting down! Exiting program...")
        return TransitionCallbackReturn.SUCCESS

    # Hàm callback khi có dữ liệu mới từ topic /cmd_vel
    def cmdVel_callback(self, data):
        self.data_cmdVel = data
        self.is_cmdVel = 1
        self.time_cmdVel_recv = time.time()

    def diff_drive_kinematics_rpm(self, vel):
        """cmd_vel (vx m/s, omega rad/s) -> (rpm_left, rpm_right) bánh mong muốn."""
        vx = vel.linear.x
        omega = self.omega_scale * vel.angular.z

        # vùng chết: lệnh quá nhỏ thì coi như đứng yên
        if abs(vx) < self.deadband_linear and abs(vel.angular.z) < self.deadband_angular:
            return 0.0, 0.0

        v_left = vx - (self.wheel_separation / 2.0) * omega
        v_right = vx + (self.wheel_separation / 2.0) * omega

        rpm_left = v_left * 60.0 / (2 * PI * self.r_banh)
        rpm_right = v_right * 60.0 / (2 * PI * self.r_banh)

        # Vượt giới hạn thì co cả 2 bánh cùng tỉ lệ (clip riêng từng bánh sẽ làm
        # đổi tỉ lệ trái/phải -> robot cua sai bán kính).
        peak = max(abs(rpm_left), abs(rpm_right))
        if peak > self.motor_rpm_max:
            scale = self.motor_rpm_max / peak
            rpm_left *= scale
            rpm_right *= scale
        return rpm_left, rpm_right

    def rpm_to_pwm(self, rpm):
        """RPM bánh mong muốn -> PWM có dấu, đã bù vùng chết motor (pwm_start)."""
        if abs(rpm) < 1e-3:
            return 0.0
        pwm = self.pwm_start + abs(rpm) / self.motor_rpm_max * (PWM_MAX - self.pwm_start)
        pwm = min(pwm, PWM_MAX)
        return pwm if rpm > 0 else -pwm

    def pwm_to_esp32_setpoint(self, pwm):
        """PWM mong muốn -> setpoint cho ESP32 (ngược công thức P,0 của firmware)."""
        return pwm / PWM_MAX * self.esp32_rpm_limit

    # Hàm điều khiển chính
    def run(self):
        if self.is_cmdVel == 1:
            if time.time() - self.time_cmdVel_recv < self.stop_timeout:
                rpm_left, rpm_right = self.diff_drive_kinematics_rpm(self.data_cmdVel)
                pwm_left = self.rpm_to_pwm(rpm_left)
                pwm_right = self.rpm_to_pwm(rpm_right)

                if self.enb_debug:
                    print(f"RPM  L={rpm_left:.1f}  R={rpm_right:.1f}   "
                          f"PWM  L={pwm_left:.0f}  R={pwm_right:.0f}")

                self.data_wheel_rpm.left = self.pwm_to_esp32_setpoint(pwm_left)
                self.data_wheel_rpm.right = self.pwm_to_esp32_setpoint(pwm_right)
            else:
                if self.enb_debug:
                    print("cmd_vel timeout - stopping")
                self.data_wheel_rpm = WheelRpm()

            self.pub_wheel_rpm.publish(self.data_wheel_rpm)
        # -- KILL NODE --
        if self.killnode:
            sys.exit(0)


def main():
    rclpy.init()
    node = ControlMotorByKinematic()
    print("launch kinematic")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
