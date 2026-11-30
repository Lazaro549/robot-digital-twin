"""Read-only WebSocket telemetry -> ROS 2 LaserScan and Odometry bridge."""
import json
import threading
import websocket
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion
from math import sin, cos


class TelemetryBridge(Node):
    def __init__(self):
        super().__init__("robot_digital_twin_telemetry_bridge")
        self.declare_parameter("websocket_url", "ws://localhost:8000/ws/telemetry")
        self.url = self.get_parameter("websocket_url").value
        self.scan_pub = self.create_publisher(LaserScan, "/scan", 10)
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.ws = websocket.WebSocketApp(self.url, on_message=self.on_message,
                                         on_error=lambda _ws, err: self.get_logger().warning(str(err)))
        self.thread = threading.Thread(target=self.ws.run_forever, daemon=True)
        self.thread.start()
        self.get_logger().info(f"Read-only telemetry bridge connected to {self.url}")

    def on_message(self, _ws, raw):
        try:
            msg = json.loads(raw)
            stamp = self.get_clock().now().to_msg()
            scan = msg["lidar"]
            out = LaserScan()
            out.header.stamp = stamp
            out.header.frame_id = scan.get("frame_id", "laser")
            out.angle_min = float(scan["angle_min"])
            out.angle_max = float(scan["angle_max"])
            out.angle_increment = float(scan["angle_increment"])
            out.range_min = float(scan["range_min"])
            out.range_max = float(scan["range_max"])
            out.ranges = [float(v) for v in scan["ranges"]]
            self.scan_pub.publish(out)

            robot = msg["odometry"]
            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id = robot.get("frame_id", "odom")
            odom.child_frame_id = robot.get("child_frame_id", "base_link")
            odom.pose.pose.position.x = float(robot["x"])
            odom.pose.pose.position.y = float(robot["y"])
            yaw = float(robot["theta"])
            odom.pose.pose.orientation = Quaternion(x=0.0, y=0.0, z=sin(yaw / 2), w=cos(yaw / 2))
            odom.twist.twist.linear.x = float(robot["v"])
            odom.twist.twist.angular.z = float(robot["omega"])
            self.odom_pub.publish(odom)
        except (KeyError, TypeError, ValueError) as exc:
            self.get_logger().warning(f"Invalid telemetry frame: {exc}")

    def destroy_node(self):
        self.ws.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TelemetryBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
