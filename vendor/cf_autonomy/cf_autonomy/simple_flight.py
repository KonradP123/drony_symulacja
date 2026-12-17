#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import time
from crazyflie_interfaces.srv import Takeoff, Land

class SimpleDroneController(Node):
    def __init__(self):
        super().__init__("simple_drone_controller")

        namespace = self.declare_parameter("namespace", "all").value

        self.takeoff_client = self.create_client(Takeoff, f"/{namespace}/takeoff")
        self.land_client = self.create_client(Land, f"/{namespace}/land")

        self.get_logger().info(f"Czekam na połączenie z dronem/dronami ('{namespace}')...")
        self.takeoff_client.wait_for_service()
        self.land_client.wait_for_service()
        self.get_logger().info("Rozpoczynam misję.")

    def fly(self):
        # 1. START (Takeoff)
        takeoff_req = Takeoff.Request()
        takeoff_req.height = 0.5  # wysokość w metrach
        takeoff_req.duration = rclpy.duration.Duration(seconds=2.0).to_msg() # czas trwania manewru

        self.get_logger().info("Wzbijam się na 0.5 metra...")
        self.takeoff_client.call_async(takeoff_req)

        # 2. CZEKANIE
        self.get_logger().info("Czekam 10 sekund...")
        time.sleep(10.0)

        # 3. LĄDOWANIE (Land)
        land_req = Land.Request()
        land_req.height = 0.0
        land_req.duration = rclpy.duration.Duration(seconds=2.0).to_msg()

        self.get_logger().info("Ląduję...")
        self.land_client.call_async(land_req)

        time.sleep(3.0)
        self.get_logger().info("Misja zakończona sukcesem!")

def main(args=None):
    rclpy.init(args=args)

    # Tworzymy węzeł
    drone_controller = SimpleDroneController()

    # Odpalamy naszą prostą sekwencję
    drone_controller.fly()

    # Sprzątamy i zamykamy
    drone_controller.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
