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

        # ================= PARAMETERS =================

        # Takeoff parameters
        self.takeoff_height = -8.0          # meters (NED)
        self.takeoff_speed = 0.1            # m/s (VERY slow, safe)
        self.takeoff_time = abs(self.takeoff_height) / self.takeoff_speed

        # Motion parameters (unchanged)
        self.base_radius = 15.0
        self.radius_amp = 5.0
        self.omega_xy = 0.05
        self.omega_r = 0.015

        # State
        self.start_time = time.time()
        self.flight_start_time = None
        self.state = "TAKEOFF"

        self.timer = self.create_timer(0.05, self.loop)

        self.get_logger().info("Weird flight with slow takeoff started")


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

        # ---------------- Offboard control mode ----------------
        off = OffboardControlMode()
        off.position = True
        off.velocity = False
        off.acceleration = False
        off.attitude = False
        off.body_rate = False
        off.timestamp = now
        self.offboard_pub.publish(off)

        # ---------------- Arm + Offboard (idempotent) ----------------
        self.send_cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1, 6)  # OFFBOARD
        self.send_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1)

        traj = TrajectorySetpoint()
        traj.timestamp = now

        t = time.time() - self.start_time

        # ================= TAKEOFF PHASE =================
        if self.state == "TAKEOFF":
            # Smooth linear ramp in Z
            z = -min(self.takeoff_speed * t, abs(self.takeoff_height))

            traj.position = [0.0, 0.0, z]
            traj.yaw = 0.0

            if z <= self.takeoff_height + 0.05:
                self.state = "FLIGHT"
                self.flight_start_time = time.time()
                self.get_logger().info("Takeoff complete → starting trajectory")

        # ================= FLIGHT PHASE =================
        else:
            tf = time.time() - self.flight_start_time

            r = self.base_radius + self.radius_amp * math.sin(self.omega_r * tf)

            x = r * math.cos(self.omega_xy * tf)
            y = 0.6 * r * math.sin(1.3 * self.omega_xy * tf)

            z = self.takeoff_height

            yaw = 0.7 * self.omega_xy * tf + 0.3 * math.sin(0.1 * tf)

            traj.position = [x, y, z]
            traj.yaw = yaw

        self.traj_pub.publish(traj)


def main():
    rclpy.init()
    node = WeirdFlight()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
