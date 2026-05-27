#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node

from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand


class WeirdFlight(Node):

    def __init__(self):
        super().__init__('weird_flight')

        self.offboard_pub = self.create_publisher(
            OffboardControlMode,
            '/fmu/in/offboard_control_mode',
            10
        )
        self.traj_pub = self.create_publisher(
            TrajectorySetpoint,
            '/fmu/in/trajectory_setpoint',
            10
        )
        self.cmd_pub = self.create_publisher(
            VehicleCommand,
            '/fmu/in/vehicle_command',
            10
        )

        # Motion parameters
        self.base_radius = 15.0
        self.radius_amp = 5.0
        self.omega_xy = 0.05
        self.omega_r = 0.015
        self.omega_z = 0.02

        self.z0 = -8.0
        self.z_amp = 1.5

        self.start_time = time.time()
        self.timer = self.create_timer(0.05, self.loop)

        self.get_logger().info("Weird non-circular flight started")


    def send_cmd(self, cmd, p1=0.0, p2=0.0):
        msg = VehicleCommand()
        msg.command = cmd
        msg.param1 = float(p1)
        msg.param2 = float(p2)
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.cmd_pub.publish(msg)


    def loop(self):
        now = int(self.get_clock().now().nanoseconds / 1000)

        # Offboard control mode
        off = OffboardControlMode()
        off.position = True
        off.velocity = False
        off.acceleration = False
        off.attitude = False
        off.body_rate = False
        off.timestamp = now
        self.offboard_pub.publish(off)

        # Arm + Offboard
        self.send_cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1, 6)
        self.send_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1)

        t = time.time() - self.start_time

        # Time-varying radius
        r = self.base_radius + self.radius_amp * math.sin(self.omega_r * t)

        # Non-circular XY motion
        x = r * math.cos(self.omega_xy * t)
        y = 0.6 * r * math.sin(1.3 * self.omega_xy * t)

        # Vertical oscillation (important!)
        z = self.z0 + self.z_amp * math.sin(self.omega_z * t)

        # Yaw NOT perfectly tangent (breaks degeneracy)
        yaw = 0.7 * self.omega_xy * t + 0.3 * math.sin(0.1 * t)

        traj = TrajectorySetpoint()
        traj.position = [x, y, z]
        traj.yaw = yaw
        traj.timestamp = now

        self.traj_pub.publish(traj)


def main():
    rclpy.init()
    node = WeirdFlight()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
