import math
import time

from geometry_msgs.msg import TwistStamped

from ..flight_test.flight_state import FlightState
from ..flight_test.flight_test_node import FlightTestNode
from .navigation import calc_target, distant_way_to_target, direction_to_target
from .phases import MissionPhase
from .velocity_planner import VelocityPlanner


class MissionNode(FlightTestNode):
    # задав час утримання дрона до початку руху до точки
    HOLD_TIME = 5.0

    # похибка при досягненні цільової точки
    ARRIVAL_RADIUS = 0.25

    def __init__(self):
        super().__init__()
        
        self.declare_parameter("offset_x", 6.4)
        self.declare_parameter("offset_y", -0.1)
        self.declare_parameter("offset_sign", -1.0)

        self.offset_x = self.get_parameter("offset_x").value
        self.offset_y = self.get_parameter("offset_y").value
        self.offset_sign = self.get_parameter("offset_sign").value

        # задаю швидкість(макимальна прискорення та крок часу)
        self.planner = VelocityPlanner(1.0, 0.5, 0.2)
        self.phase = None

        self.velocity_publisher = self.create_publisher(
            TwistStamped, "/ap/v1/cmd_vel", 10
        )

    def move(self, vx, vy):
        cmd = TwistStamped()
        cmd.header.frame_id = "map"
        cmd.header.stamp = self.get_clock().now().to_msg()

        #  рух по горизонтальних осях
        cmd.twist.linear.x = vx
        cmd.twist.linear.y = vy

        self.velocity_publisher.publish(cmd)

    def enter_phase(self, phase):
        self.phase = phase

        #  час теперішньої фази
        self.phase_started_at = time.monotonic()

    def control_loop(self):
        if self.odometry is None:
            return

        if self.state != FlightState.HOVERING:
            super().control_loop()
            return

        p = self.odometry.pose.pose.position

        if self.phase is None:
            self.start_z = p.z

            # рахую цільову точку від початкового положення дрона
            self.target = calc_target(
                p.x, p.y, self.offset_x, self.offset_y, self.offset_sign
            )

            self.get_logger().info(f"Start x0={p.x:.3f}, y0={p.y:.3f}")
            self.get_logger().info(
                f"Goal x={self.target[0]:.3f}, y={self.target[1]:.3f}"
            )

            self.enter_phase(MissionPhase.ASCENDING)

        if self.phase == MissionPhase.ASCENDING:
            # перевіряю, чи досягнуто необхідної висоти
            if p.z - self.start_z >= 0.9 * self.TAKEOFF_ALTITUDE:
                self.get_logger().info("Altitude reached, holding position")
                self.enter_phase(MissionPhase.HOLDING_POSITION)

        elif self.phase == MissionPhase.HOLDING_POSITION:
            # після утримання 5сек дозвіл на рух до точки
            if time.monotonic() - self.phase_started_at >= self.HOLD_TIME:
                self.get_logger().info("Flying to the goal")
                self.enter_phase(MissionPhase.APPROACHING)

        elif self.phase == MissionPhase.APPROACHING:
            self.approach(p)

    def approach(self, p):
        tx, ty = self.target
        distance = distant_way_to_target(p.x, p.y, tx, ty)
        v = self.odometry.twist.twist.linear

        # перевіряю відстань до цілі та поточну швидкість дрона
        if distance <= self.ARRIVAL_RADIUS and math.hypot(v.x, v.y) < 0.1:
            self.move(0.0, 0.0)

            self.get_logger().info(
                f"Final x={p.x:.3f}, y={p.y:.3f}, error e={distance:.3f} m"
            )

            self.state = FlightState.LANDING
            return

        # розраховую швидкість і напрямок руху до цільової точки
        speed = self.planner.next_speed(distance)
        ux, uy = direction_to_target(p.x, p.y, tx, ty)

        self.move(speed * ux, speed * uy)

        self.get_logger().info(
            f"{distance:.2f} m to goal, speed {speed:.2f} m/s",
            throttle_duration_sec=1.0,
        )