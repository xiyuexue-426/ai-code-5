"""Bridge Gazebo Harmonic camera images into ROS 2 sensor_msgs/Image.

The system ros_gz_bridge is built against Fortress (ignition-transport11),
so it cannot talk to PX4's Harmonic simulator. This node uses Harmonic's
Python bindings (gz.transport13 / gz.msgs10) directly.
"""
import array

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from gz.transport13 import Node as GzNode
from gz.msgs10.image_pb2 import Image as GzImage
from gz.msgs10 import image_pb2

DEFAULT_GZ_TOPIC = ('/world/default/model/x500_mono_cam_down_0/link/'
                    'camera_link/sensor/camera/image')

# gz pixel format -> (ROS encoding, bytes per pixel)
FORMATS = {
    image_pb2.RGB_INT8: ('rgb8', 3),
    image_pb2.RGBA_INT8: ('rgba8', 4),
    image_pb2.BGRA_INT8: ('bgra8', 4),
    image_pb2.L_INT8: ('mono8', 1),
}


class GzImageBridge(Node):
    def __init__(self):
        super().__init__('gz_image_bridge')
        self.declare_parameter('gz_topic', DEFAULT_GZ_TOPIC)
        self.declare_parameter('ros_topic', '/camera/image_raw')
        self.declare_parameter('frame_id', 'camera_link')
        gz_topic = self.get_parameter('gz_topic').value
        ros_topic = self.get_parameter('ros_topic').value
        self.frame_id = self.get_parameter('frame_id').value

        self.pub = self.create_publisher(Image, ros_topic, qos_profile_sensor_data)
        self.count = 0
        self.warned_format = False

        # Keep a reference, otherwise the subscription is garbage-collected.
        self.gz_node = GzNode()
        if not self.gz_node.subscribe(GzImage, gz_topic, self.on_gz_image):
            raise RuntimeError(f'订阅 Gazebo 话题失败: {gz_topic}')
        self.get_logger().info(f'{gz_topic}  ->  {ros_topic}')
        self.create_timer(5.0, self.report)

    def on_gz_image(self, msg):
        # Called from a gz-transport thread.
        fmt = FORMATS.get(msg.pixel_format_type)
        if fmt is None:
            if not self.warned_format:
                self.get_logger().warn(f'不支持的像素格式: {msg.pixel_format_type}')
                self.warned_format = True
            return
        encoding, bpp = fmt
        out = Image()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.frame_id
        out.width = msg.width
        out.height = msg.height
        out.encoding = encoding
        out.is_bigendian = 0
        out.step = msg.step if msg.step else msg.width * bpp
        # 直接赋 bytes 会逐元素校验（约 0.17 s/帧），用 array 只需约 1.5 ms
        out.data = array.array("B", msg.data)
        if not rclpy.ok():
            return  # 节点正在退出，gz 线程还在回调，忽略
        try:
            self.pub.publish(out)
        except Exception:
            return
        self.count += 1

    def report(self):
        self.get_logger().info(f'近 5 秒转发 {self.count} 帧')
        self.count = 0


def main():
    rclpy.init()
    node = GzImageBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
