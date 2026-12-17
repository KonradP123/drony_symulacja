#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.duration import Duration
import numpy as np
from scipy.spatial.transform import Rotation as R
from scipy.optimize import linear_sum_assignment

from geometry_msgs.msg import PoseStamped, TransformStamped
from motion_capture_tracking_interfaces.msg import NamedPoseArray, NamedPose
from tf2_ros import TransformBroadcaster


class EkfToPoses(Node):
    def __init__(self):
        super().__init__("ekf_to_poses")

        # Parametry
        self.declare_parameter("drone_names", ["cf_1"])
        self.declare_parameter("initial_positions", [0.0, 0.0, 0.0])
        self.declare_parameter("max_initial_distance", 0.5)
        self.declare_parameter("use_firmware_orientation", True)

        self.drone_names = list(
            self.get_parameter("drone_names").get_parameter_value().string_array_value
        )
        self.use_firmware_orientation = (
            self.get_parameter("use_firmware_orientation").get_parameter_value().bool_value
        )
        
        self.marker_offsets = {}
        for name in self.drone_names:
            self.declare_parameter(f"{name}.marker_offset", [0.0, 0.0, 0.0])
            offset = self.get_parameter(f"{name}.marker_offset").get_parameter_value().double_array_value
            self.marker_offsets[name] = np.array(offset)

        flat = list(
            self.get_parameter("initial_positions").get_parameter_value().double_array_value
        )
        n = len(self.drone_names)
        if len(flat) != 3 * n:
            raise RuntimeError(
                f"initial_positions ma {len(flat)} elementów, oczekiwano {3*n} (3 na drona)"
            )
        self.initial_positions = {
            self.drone_names[i]: np.array(flat[3*i : 3*i+3]) for i in range(n)
        }
        self.max_initial_distance = float(
            self.get_parameter("max_initial_distance").value
        )

        self.get_logger().info(f"Tracked drones: {self.drone_names}")
        self.get_logger().info(f"Use firmware orientation: {self.use_firmware_orientation}")
        
        for name, off in self.marker_offsets.items():
            self.get_logger().info(f"  {name} marker_offset = {off.tolist()} m")
        for name, ip in self.initial_positions.items():
            self.get_logger().info(f"  {name} initial_position = {ip.tolist()}")

        # Stan: rotacja per dron + flaga czy mamy już firmware pose
        self.current_rotations = {name: R.identity() for name in self.drone_names}
        self.has_firmware_pose = {name: False for name in self.drone_names}

        # Mapowanie nazwa_tracka_z_mocapu (obj_0, obj_1, ...) → cf_name.
        # Nazwy z /mocap/named_poses są stabilne (ID tracka w EKF), w przeciwieństwie
        # do indeksów w /mocap/poses, które przesuwają się, gdy jakiś track zniknie.
        self.track_to_cf = {}
        # Ostatnia znana pozycja markera każdego drona (do ponownego przypisania po zgubieniu).
        self.last_positions = dict(self.initial_positions)

        # QoS dla subskrypcji z mocapu (bez deadline — mocap go nie oferuje)
        sub_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # QoS dla publishera /poses (z deadline — crazyflie_server tego wymaga, 24 Hz)
        pub_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            deadline=Duration(seconds=0, nanoseconds=int(1e9 / 24.0)),
        )

        # Publisher /poses (czyta crazyflie_server)
        self.pub = self.create_publisher(NamedPoseArray, "/poses", pub_qos)
        self.tf_bc = TransformBroadcaster(self)

        # Subskrypcja firmware pose per dron (tylko jeśli używamy orientacji)
        if self.use_firmware_orientation:
            for name in self.drone_names:
                self.create_subscription(
                    PoseStamped,
                    f"/{name}/pose",
                    lambda msg, n=name: self._on_firmware_pose(msg, n),
                    10,
                )
        else:
            self.get_logger().info("Orientacja z firmware wyłączona. Subskrypcje ominięte.")

        # Subskrypcja z mocapu
        self.create_subscription(
            NamedPoseArray, "/mocap/named_poses", self._on_mocap, sub_qos
        )

        self.get_logger().info("ekf_to_poses ready. Waiting for /mocap/named_poses...")

    def _on_firmware_pose(self, msg: PoseStamped, name: str):
        q = msg.pose.orientation
        try:
            self.current_rotations[name] = R.from_quat([q.x, q.y, q.z, q.w])
            if not self.has_firmware_pose[name]:
                self.get_logger().info(
                    f"[{name}] Got first firmware pose, using its orientation for offset compensation."
                )
                self.has_firmware_pose[name] = True
        except ValueError:
            self.get_logger().warn(f"[{name}] Invalid quaternion from firmware: {q}")

    def _assign_tracks(self, positions):
        """Przypisuje drony bez tracka do wolnych tracków mocapu (Hungarian).

        Kandydat dla drona to track najbliżej jego ostatniej znanej pozycji
        (na starcie: initial_position z crazyflies.yaml), nie dalej niż
        max_initial_distance. Przypisanie raz zrobione trzyma się nazwy tracka,
        dopóki EKF go nie usunie.
        """
        free_cfs = [n for n in self.drone_names if n not in self.track_to_cf.values()]
        free_tracks = [t for t in positions if t not in self.track_to_cf]
        if not free_cfs or not free_tracks:
            return

        cost = np.array([
            [np.linalg.norm(positions[t] - self.last_positions[cf]) for cf in free_cfs]
            for t in free_tracks
        ])
        for r, c in zip(*linear_sum_assignment(cost)):
            track, cf = free_tracks[r], free_cfs[c]
            if cost[r, c] > self.max_initial_distance:
                self.get_logger().warn(
                    f"[{cf}] najbliższy marker {track} jest {cost[r, c]:.2f} m od "
                    f"{self.last_positions[cf].round(2).tolist()} "
                    f"(limit {self.max_initial_distance} m). Czekam...",
                    throttle_duration_sec=2.0,
                )
                continue
            self.track_to_cf[track] = cf
            self.get_logger().info(
                f"[{cf}] przypisany do {track} @ {positions[track].round(3).tolist()} "
                f"(dist={cost[r, c]:.3f} m)"
            )

    def _on_mocap(self, msg: NamedPoseArray):
        positions = {}
        for named in msg.poses:
            p = np.array([named.pose.position.x, named.pose.position.y, named.pose.position.z])
            if np.all(np.isfinite(p)):
                positions[named.name] = p

        # Track usunięty przez EKF → dron traci przypisanie i szuka go od nowa
        # przy ostatniej znanej pozycji.
        for track in [t for t in self.track_to_cf if t not in positions]:
            cf = self.track_to_cf.pop(track)
            self.get_logger().warn(f"[{cf}] zgubiony track {track}, szukam ponownie.")

        self._assign_tracks(positions)

        out = NamedPoseArray()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = "world"

        for track, name in self.track_to_cf.items():
            p = positions[track]
            self.last_positions[name] = p

            # Jeśli wyłączone, używamy wprost wektora z konfiguracji (bez obrotu)
            if self.use_firmware_orientation:
                offset_world = self.current_rotations[name].apply(self.marker_offsets[name])
                q_tf = self.current_rotations[name].as_quat()
            else:
                offset_world = self.marker_offsets[name]
                q_tf = [0.0, 0.0, 0.0, 1.0]

            np_msg = NamedPose()
            np_msg.name = name
            
            # Mocap publikuje już w układzie świata drona (x = nos przy starcie,
            # y w lewo, z w górę; patrz mocap_ros_master world_origin.yaml),
            # więc pozycja idzie 1:1, bez zamian osi.
            np_msg.pose.position.x = p[0] - offset_world[0]
            np_msg.pose.position.y = p[1] - offset_world[1]
            np_msg.pose.position.z = p[2] - offset_world[2]
            np_msg.pose.orientation.x = float("nan")
            np_msg.pose.orientation.y = float("nan")
            np_msg.pose.orientation.z = float("nan")
            np_msg.pose.orientation.w = float("nan")

            out.poses.append(np_msg)

            # TF world → cf_X (dla rviz)
            tf = TransformStamped()
            tf.header = out.header
            tf.child_frame_id = name
            tf.transform.translation.x = np_msg.pose.position.x
            tf.transform.translation.y = np_msg.pose.position.y
            tf.transform.translation.z = np_msg.pose.position.z
            tf.transform.rotation.x = q_tf[0]
            tf.transform.rotation.y = q_tf[1]
            tf.transform.rotation.z = q_tf[2]
            tf.transform.rotation.w = q_tf[3]
            self.tf_bc.sendTransform(tf)

        self.pub.publish(out)


def main():
    rclpy.init()
    rclpy.spin(EkfToPoses())
    rclpy.shutdown()


if __name__ == "__main__":
    main()