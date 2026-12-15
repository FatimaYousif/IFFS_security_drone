#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from geometry_msgs.msg import Point
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
)


class Drone:
 
    def __init__(self, node: Node, ns: str, sys_id: int, pos_topic: str):
        self.node = node
        self.sys_id = sys_id
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.pub_mode = node.create_publisher(
            OffboardControlMode, f"/{ns}/fmu/in/offboard_control_mode", qos)
        self.pub_sp = node.create_publisher(
            TrajectorySetpoint, f"/{ns}/fmu/in/trajectory_setpoint", qos)
        self.pub_cmd = node.create_publisher(
            VehicleCommand, f"/{ns}/fmu/in/vehicle_command", qos)
        self.sub_pos = node.create_subscription(
            VehicleLocalPosition, f"/{ns}/fmu/out/{pos_topic}", self._pos_cb, qos)

        self.pos = None          # [x, y, z] local NED
        self.setpoint = [0.0, 0.0, 0.0]

    def _pos_cb(self, msg):
        self.pos = [msg.x, msg.y, msg.z]

    def _now_us(self):
        return int(self.node.get_clock().now().nanoseconds / 1000)

    def send_offboard_heartbeat(self):
        """Must be streamed continuously (>2 Hz) for offboard mode."""
        m = OffboardControlMode()
        m.timestamp = self._now_us()
        m.position = True
        m.velocity = False
        m.acceleration = False
        m.attitude = False
        m.body_rate = False
        self.pub_mode.publish(m)

        sp = TrajectorySetpoint()
        sp.timestamp = self._now_us()
        sp.position = [float(v) for v in self.setpoint]
        sp.yaw = 0.0
        self.pub_sp.publish(sp)

    def command(self, cmd, p1=0.0, p2=0.0):
        c = VehicleCommand()
        c.timestamp = self._now_us()
        c.command = cmd
        c.param1 = float(p1)
        c.param2 = float(p2)
        c.target_system = self.sys_id
        c.target_component = 1
        c.source_system = 255
        c.source_component = 1
        c.from_external = True
        self.pub_cmd.publish(c)

    def offboard_and_arm(self):
        # DO_SET_MODE: custom mode 1, sub-mode 6 = offboard
        self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
        self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

    def land(self):
        self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)

    def reached(self, target, tol):
        if self.pos is None:
            return False
        return math.dist(self.pos, target) < tol


class DroneRelay(Node):
    def __init__(self):
        super().__init__("drone_relay")

        # ---- parameters ----
        self.declare_parameter("ns1", "px4_1")
        self.declare_parameter("ns2", "px4_2")
        self.declare_parameter("sys_id1", 2)
        self.declare_parameter("sys_id2", 3)
        self.declare_parameter("pos_topic", "vehicle_local_position")
        self.declare_parameter("takeoff_alt", 2.0)      # m
        self.declare_parameter("move_x", 1.0)           # m (drone1 goes x = 1 m)
        self.declare_parameter("d2_offset_x", 0.0)
        self.declare_parameter("d2_offset_y", 1.0)
        self.declare_parameter("tolerance", 0.3)        # m

        g = lambda n: self.get_parameter(n).value
        self.alt = g("takeoff_alt")
        self.move_x = g("move_x")
        self.off = (g("d2_offset_x"), g("d2_offset_y"))
        self.tol = g("tolerance")

        self.d1 = Drone(self, g("ns1"), g("sys_id1"), g("pos_topic"))
        self.d2 = Drone(self, g("ns2"), g("sys_id2"), g("pos_topic"))

        # Position channel drone1 -> drone2 (in drone1's local frame)
        self.pos_pub = self.create_publisher(Point, "/drone1/position", 10)
        self.pos_sub = self.create_subscription(
            Point, "/drone1/position", self._target_cb, 10)

        self.s1 = "WARMUP"
        self.s2 = "WAIT"
        self.count1 = 0
        self.count2 = 0
        self.target_d2 = None  # target in drone2's local frame

        self.d1.setpoint = [0.0, 0.0, -self.alt]
        self.create_timer(0.1, self.loop)  # 10 Hz
        self.get_logger().info("Waiting for drones...")

    # ---- drone2 receives drone1's position ----
    def _target_cb(self, msg: Point):
        if self.target_d2 is not None:
            return
        # convert from drone1 local frame to drone2 local frame
        self.target_d2 = [msg.x - self.off[0], msg.y - self.off[1], msg.z]
        self.get_logger().info(
            f"Drone2 got target (d1 frame) [{msg.x:.2f}, {msg.y:.2f}, {msg.z:.2f}] "
            f"-> (d2 frame) {self.target_d2}")
        self.s2 = "WARMUP"
        self.count2 = 0

    def loop(self):
        self.run_drone1()
        self.run_drone2()

    # ---- drone 1 state machine ----
    def run_drone1(self):
        d = self.d1
        if self.s1 == "DONE" or self.s1 == "LANDING":
            return  # offboard heartbeat stops, PX4 land mode takes over
        if d.pos is None:
            return  # no telemetry yet

        d.send_offboard_heartbeat()

        if self.s1 == "WARMUP":
            self.count1 += 1
            if self.count1 == 10:
                d.offboard_and_arm()
                self.s1 = "TAKEOFF"
                self.get_logger().info("Drone1: arming + takeoff")

        elif self.s1 == "TAKEOFF":
            if d.reached([0.0, 0.0, -self.alt], self.tol):
                d.setpoint = [self.move_x, 0.0, -self.alt]
                self.s1 = "MOVE"
                self.get_logger().info(f"Drone1: moving to x = {self.move_x} m")

        elif self.s1 == "MOVE":
            if d.reached(d.setpoint, self.tol):
                p = Point(x=float(d.pos[0]), y=float(d.pos[1]), z=float(d.pos[2]))
                for _ in range(3):  # send a few times for reliability
                    self.pos_pub.publish(p)
                self.get_logger().info(
                    f"Drone1: position sent [{p.x:.2f}, {p.y:.2f}, {p.z:.2f}], landing")
                d.land()
                self.s1 = "LANDING"

    # ---- drone 2 state machine ----
    def run_drone2(self):
        d = self.d2
        if self.s2 == "WAIT" or d.pos is None:
            return

        d.send_offboard_heartbeat()

        if self.s2 == "WARMUP":
            # takeoff straight up to the target altitude at its own x,y
            d.setpoint = [d.pos[0], d.pos[1], self.target_d2[2]]
            self.count2 += 1
            if self.count2 == 10:
                d.offboard_and_arm()
                self.s2 = "TAKEOFF"
                self.get_logger().info("Drone2: arming + takeoff")

        elif self.s2 == "TAKEOFF":
            if abs(d.pos[2] - self.target_d2[2]) < self.tol:
                d.setpoint = list(self.target_d2)
                self.s2 = "MOVE"
                self.get_logger().info("Drone2: flying to target")

        elif self.s2 == "MOVE":
            if d.reached(self.target_d2, self.tol):
                self.s2 = "HOLD"
                self.get_logger().info("Drone2: reached target, holding")
        # HOLD: heartbeat keeps streaming the same setpoint


def main():
    rclpy.init()
    node = DroneRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
