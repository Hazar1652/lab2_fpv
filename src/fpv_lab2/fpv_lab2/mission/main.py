import rclpy

from ..flight_test.flight_state import FlightState
from .mission_node import MissionNode


def main():
    rclpy.init()
    node = MissionNode()
    while node.state not in (FlightState.FINISHED, FlightState.ERROR):
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()
