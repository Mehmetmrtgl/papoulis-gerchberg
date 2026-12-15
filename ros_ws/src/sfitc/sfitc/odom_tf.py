"""Odometri konusunu TF'ye çevirir (kayıtta /tf yok).

Kamerasız LiDAR tabanı (citrusfarm.yaml, KAMERASIZ) için: icp_odometry'nin guess_frame_id'si tekerlek odometrisinden
gelen bir TF ister. Bu düğüm /jackal_velocity_controller/odom'u ebeveyn `ebeveyn` (varsayılan teker_odom) → çocuk
`cocuk` (base_link) dönüşümü olarak, mesajın damgasıyla yayınlar. Görsel kolların TF'si yok (publish_tf: false), yani
base_link'in tek ebeveyni olur.
"""
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class OdomTf(Node):
    def __init__(self):
        super().__init__("odom_tf")
        self.declare_parameter("giris", "/jackal_velocity_controller/odom")
        self.declare_parameter("ebeveyn", "teker_odom")
        self.declare_parameter("cocuk", "base_link")
        self.eb = str(self.get_parameter("ebeveyn").value)
        self.co = str(self.get_parameter("cocuk").value)
        self.br = TransformBroadcaster(self)
        self.create_subscription(Odometry, str(self.get_parameter("giris").value), self.cb, 100)
        self.get_logger().info(f"[odom_tf] {self.get_parameter('giris').value} → TF {self.eb} → {self.co}")

    def cb(self, m):
        t = TransformStamped()
        t.header.stamp = m.header.stamp
        t.header.frame_id = self.eb
        t.child_frame_id = self.co
        p, q = m.pose.pose.position, m.pose.pose.orientation
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = p.x, p.y, p.z
        t.transform.rotation = q
        self.br.sendTransform(t)


def main():
    rclpy.init()
    n = OdomTf()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
