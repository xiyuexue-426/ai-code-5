"""红色降落板检测（OpenCV HSV 阈值）。

订阅: /camera/image_raw (sensor_msgs/Image)
发布:
  /target/offset  (geometry_msgs/PointStamped)，只在检测到目标时发布
      point.x = 目标中心水平偏移，归一化到 [-1, 1]，右为正
      point.y = 目标中心垂直偏移，归一化到 [-1, 1]，下为正
      point.z = 目标面积占画面比例 (0~1)
  /target/debug_image (sensor_msgs/Image)，画了框的调试图
每 5 秒打印一次识别率（检测到的帧 / 处理的帧）。
"""
import array

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

PROC_WIDTH = 640  # 缩小后处理，省 CPU


class TargetDetector(Node):
    def __init__(self):
        super().__init__('target_detector')
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('min_area_ratio', 0.001)  # 小于画面 0.1% 视为噪声
        self.declare_parameter('publish_debug', True)
        topic = self.get_parameter('image_topic').value
        self.min_area_ratio = self.get_parameter('min_area_ratio').value
        self.publish_debug = self.get_parameter('publish_debug').value

        self.bridge = CvBridge()
        self.sub = self.create_subscription(Image, topic, self.on_image, qos_profile_sensor_data)
        self.pub_offset = self.create_publisher(PointStamped, '/target/offset', 10)
        self.pub_debug = self.create_publisher(Image, '/target/debug_image', qos_profile_sensor_data)
        self.frames = 0
        self.hits = 0
        self.create_timer(5.0, self.report)
        self.get_logger().info(f'订阅 {topic}')

    def detect(self, bgr):
        """返回 (cx, cy, area, contour) 或 None，坐标基于传入图像。"""
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        # 红色在 HSV 色相两端，需要两段阈值
        m1 = cv2.inRange(hsv, (0, 120, 70), (10, 255, 255))
        m2 = cv2.inRange(hsv, (170, 120, 70), (180, 255, 255))
        mask = cv2.morphologyEx(m1 | m2, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None
        c = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(c)
        h, w = mask.shape
        if area < self.min_area_ratio * w * h:
            return None
        m = cv2.moments(c)
        return m['m10'] / m['m00'], m['m01'] / m['m00'], area, c

    def on_image(self, msg):
        bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        scale = PROC_WIDTH / bgr.shape[1]
        small = cv2.resize(bgr, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        h, w = small.shape[:2]
        self.frames += 1

        result = self.detect(small)
        if result is not None:
            cx, cy, area, contour = result
            self.hits += 1
            out = PointStamped()
            out.header = msg.header
            out.point.x = (cx - w / 2) / (w / 2)
            out.point.y = (cy - h / 2) / (h / 2)
            out.point.z = area / (w * h)
            self.pub_offset.publish(out)

        if self.publish_debug and self.pub_debug.get_subscription_count() > 0:
            cv2.drawMarker(small, (w // 2, h // 2), (255, 255, 0), cv2.MARKER_CROSS, 30, 2)
            if result is not None:
                cv2.drawContours(small, [contour], -1, (0, 255, 0), 2)
                cv2.circle(small, (int(cx), int(cy)), 6, (0, 255, 0), -1)
            dbg = Image()
            dbg.header = msg.header
            dbg.height, dbg.width = small.shape[:2]
            dbg.encoding = 'bgr8'
            dbg.step = dbg.width * 3
            # cv2_to_imgmsg 内部直接赋 bytes，很慢；用 array 快约 100 倍
            dbg.data = array.array('B', small.tobytes())
            self.pub_debug.publish(dbg)

    def report(self):
        if self.frames:
            rate = 100.0 * self.hits / self.frames
            self.get_logger().info(f'近 5 秒: 处理 {self.frames} 帧, 检测到 {self.hits} 帧 ({rate:.0f}%)')
        self.frames = 0
        self.hits = 0


def main():
    rclpy.init()
    node = TargetDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
