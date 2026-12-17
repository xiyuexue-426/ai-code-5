"""在正在运行的 Gazebo Harmonic 世界里放一个红色降落板。

用法: ros2 run course_uav spawn_target --x 3.0 --y 0.0 [--size 1.0] [--name target_pad]
Gazebo 世界坐标与 MAVROS 本地坐标基本一致（PX4 默认在原点生成无人机）。
"""
import argparse
import sys

from gz.transport13 import Node as GzNode
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.boolean_pb2 import Boolean

PAD_SDF = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <collision name="collision">
        <geometry><box><size>{size} {size} 0.02</size></box></geometry>
      </collision>
      <visual name="visual">
        <geometry><box><size>{size} {size} 0.02</size></box></geometry>
        <material>
          <ambient>1 0 0 1</ambient>
          <diffuse>1 0 0 1</diffuse>
          <specular>0.1 0.1 0.1 1</specular>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""


def main():
    parser = argparse.ArgumentParser(description='Spawn a red landing pad')
    parser.add_argument('--x', type=float, required=True)
    parser.add_argument('--y', type=float, required=True)
    parser.add_argument('--size', type=float, default=1.0, help='边长 (m)')
    parser.add_argument('--name', default='target_pad')
    parser.add_argument('--world', default='default')
    # ros2 run 可能附带 --ros-args，忽略未知参数
    args, _ = parser.parse_known_args()

    req = EntityFactory()
    req.sdf = PAD_SDF.format(name=args.name, size=args.size)
    req.pose.position.x = args.x
    req.pose.position.y = args.y
    req.pose.position.z = 0.01
    req.allow_renaming = False

    service = f'/world/{args.world}/create'
    ok, rep = GzNode().request(service, req, EntityFactory, Boolean, 3000)
    if ok and rep.data:
        print(f'已生成 {args.name} 于 ({args.x}, {args.y})，边长 {args.size} m')
        return 0
    print(f'生成失败（服务 {service} 无响应或同名模型已存在）', file=sys.stderr)
    return 1


if __name__ == '__main__':
    sys.exit(main())
