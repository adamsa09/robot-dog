import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from std_msgs.msg import Float64MultiArray

from robot_dog_control.leg_ik import leg_ik

class IKNode(Node):
    def __init__(self):
        super().__init__('ik_node')

        self.create_subscription(
            Point,
            'foot_position',
            self.on_foot_position,
            10
        )

        self.angles_pub = self.create_publisher(Float64MultiArray, 'servo_angles', 10)

        self.get_logger().info('IK Node ready')

    def on_foot_position(self, msg):
        angles = leg_ik(msg.x, msg.y, msg.z)

        if angles is None:
            self.get_logger().warn(f'Cannot reach {msg.x}, {msg.y}, {msg.z}')
            return

        self.angles_pub.publish(Float64MultiArray(data=angles))

def main():
    rclpy.init()
    node = IKNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
