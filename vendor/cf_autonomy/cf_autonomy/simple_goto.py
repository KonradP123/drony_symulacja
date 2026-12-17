#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import time
from crazyflie_interfaces.srv import Takeoff, Land, GoTo


class SimpleDroneController(Node):
    def __init__(self):
        super().__init__("simple_drone_controller")

        namespace = self.declare_parameter("namespace", "all").value

        self.takeoff_client = self.create_client(Takeoff, f"/{namespace}/takeoff")
        self.land_client = self.create_client(Land, f"/{namespace}/land")
        self.goto_client = self.create_client(GoTo, f"/{namespace}/go_to")

        self.get_logger().info(
            f"Czekam na połączenie z dronem/dronami ('{namespace}') "
            "— serwisy takeoff/land/go_to..."
        )
        self.takeoff_client.wait_for_service()
        self.land_client.wait_for_service()
        self.goto_client.wait_for_service()
        self.get_logger().info("Rozpoczynam misję.")

    def fly(self):
        # 1. START (Takeoff)
        takeoff_req = Takeoff.Request()
        takeoff_req.height = 0.5  # wysokość w metrach
        takeoff_req.duration = rclpy.duration.Duration(seconds=2.0).to_msg()
        self.get_logger().info("Wzbijam się na 0.5 metra...")
        self.takeoff_client.call_async(takeoff_req)

        self.get_logger().info("Czekam 4 sekundy na stabilizację po starcie...")
        time.sleep(4.0)

        goto_req = GoTo.Request()
        goto_req.group_mask = 0
        goto_req.relative = True          # ruch względem obecnej pozycji
        goto_req.goal.x = -0.5            # do tyłu
        goto_req.goal.y = 0.0            # "prawo" = -y w układzie ROS (przy yaw=0)
        goto_req.goal.z = 0.0             # bez zmiany wysokości
        goto_req.yaw = 0.0
        goto_req.duration = rclpy.duration.Duration(seconds=2.0).to_msg()
        self.get_logger().info("Lecę 0.5 metra w prawo...")
        self.goto_client.call_async(goto_req)

        # 4. CZEKANIE (na dokończenie manewru + zawis)
        self.get_logger().info("Czekam 6 sekund...")
        time.sleep(6.0)

        # 5. LĄDOWANIE (Land)
        land_req = Land.Request()
        land_req.height = 0.0
        land_req.duration = rclpy.duration.Duration(seconds=2.0).to_msg()
        self.get_logger().info("Ląduję...")
        self.land_client.call_async(land_req)

        # Dajemy 3 sekundy na spokojne wykonanie komendy lądowania
        time.sleep(3.0)
        self.get_logger().info("Misja zakończona sukcesem!")


def main(args=None):
    rclpy.init(args=args)
    drone_controller = SimpleDroneController()
    drone_controller.fly()
    drone_controller.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()