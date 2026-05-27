#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node

from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand


class YawOnly(Node):

    def __init__(self):
        super().__init__('yaw_only')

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

        # Fixed position (NED frame)
        self.x0 = 0.0
        self.y0 = 0.0
        self.z0 = -8.0   # 8 meters altitude

        # Yaw rate (rad/s)
        self.yaw_rate = 0.05

        self.start_time = time.time()
        self.timer = self.create_timer(0.05, self.loop)

        self.get_logger().info("Yaw-only rotation started")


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

        # Offboard control mode (position + yaw)
        off = OffboardControlMode()
        off.position = True
        off.velocity = False
        off.acceleration = False
        off.attitude = False
        off.body_rate = False
        off.timestamp = now
        self.offboard_pub.publish(off)

        # Arm + switch to offboard
        self.send_cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1, 6)
        self.send_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1)

        t = time.time() - self.start_time

        # Yaw rotation only
        yaw = self.yaw_rate * t

        traj = TrajectorySetpoint()
        traj.position = [self.x0, self.y0, self.z0]
        traj.yaw = yaw
        traj.timestamp = now

        self.traj_pub.publish(traj)


def main():
    rclpy.init()
    node = YawOnly()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
