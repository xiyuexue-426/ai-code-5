# 无人车到无人机的跨平台迁移（大作业 · 题目 4）

基于 PX4 SITL + Gazebo Harmonic + ROS 2 的无人机任务仿真：起飞后按航点搜索地面目标，
用下视相机识别红色降落板，飞到其正上方后自动下降并在目标上降落，同时记录评价指标。

```
起飞 → 航点搜索 → 发现目标 → 对准 → 下降 → AUTO.LAND → 输出指标
```

## 环境

| 项目 | 版本 / 说明 |
|---|---|
| 系统 | Ubuntu 22.04 |
| ROS 2 | Humble |
| PX4 | `v1.18.0-beta1-1928-gae393819f8`，位于 `~/uav/PX4-Autopilot`（不存在时自动回退到 `./uav/PX4-Autopilot`） |
| Gazebo | Harmonic（`gz-sim8` 8.16.0），与课程用的 Fortress 6.18 共存安装 |
| 机型 | `gz_x500_mono_cam_down`（x500 + 下视单目相机） |
| MAVROS | 2.17.0，连接 `udp://:14540@127.0.0.1:14580` |
| 其它 | `python3-gz-transport13`、`cv_bridge`、OpenCV 4.11 |

> **MAVROS 话题没有 `/mavros` 前缀**：是 `/state`、`/cmd/arming`，不是 `/mavros/state`。
> `/local_position/pose` 使用 **BEST_EFFORT** QoS，订阅时必须显式设置，否则收不到数据。

## 目录结构

```
homework4/
├── README.md                 本文件
├── 题目4_计划书.md            开题用的计划书
└── drone_ws/                 ROS 2 工作空间
    ├── run_sim.sh            一键启动仿真环境
    ├── logs/                 各程序日志（运行时生成）
    ├── results/
    │   ├── missions.csv      每次任务的指标（自动追加）
    │   └── summary.md        统计报告（eval_mission 生成）
    └── src/course_uav/       ament_python 包
        ├── package.xml
        ├── setup.py
        ├── setup.cfg         ← 必须有，否则 ros2 run 找不到可执行文件
        └── course_uav/
            ├── offboard_demo.py     最小示例：起飞 + 航点循环 + 降落
            ├── gz_image_bridge.py   Gazebo 相机图像 → ROS 2 话题
            ├── spawn_target.py      在仿真世界里放红色降落板
            ├── target_detector.py   颜色检测，输出目标在画面中的偏移
            ├── drone_mission.py     完整任务：搜索 + 对准 + 降落 + 记录
            └── eval_mission.py      统计 missions.csv，生成 Markdown 报告
```

## 编译

本仓库不包含 PX4 源码（约 2.3 GB，属第三方仓库），需要先自行获取到 `~/uav/PX4-Autopilot`：

```bash
mkdir -p ~/uav && cd ~/uav
git clone https://github.com/PX4/PX4-Autopilot.git
cd PX4-Autopilot
git checkout ae393819f810d275ca52282ec26d4a5239420d67
```

只需初始化仿真必需的子模块，**不要**全量 `--init`（会额外拉 NuttX、gazebo-classic、tflite 等 1 GB 以上，SITL 用不到）：

```bash
git submodule update --init --jobs 4 -- \
  src/modules/mavlink/mavlink Tools/simulation/gz src/drivers/gps/devices \
  src/lib/events/libevents src/modules/uxrce_dds_client/Micro-XRCE-DDS-Client \
  src/lib/crypto/monocypher src/lib/crypto/libtomcrypt src/lib/crypto/libtommath \
  src/lib/heatshrink/heatshrink src/lib/ulog_cpp
```

然后编译一次固件（约 5–10 分钟），后续启动只需 `make px4_sitl`：

```bash
cd ~/uav/PX4-Autopilot
make px4_sitl gz_x500_mono_cam_down
```

Gazebo、MAVROS 等系统依赖可用仓库根目录的 `setup_env_apt.sh` 安装（支持 `--dry-run` 预览）。

ROS 2 包改动后必须重新编译（没有用 `--symlink-install`）：

```bash
cd ~/homework4/drone_ws
source /opt/ros/humble/setup.bash
colcon build
```

## 运行

需要两个终端。第一个启动整个仿真环境，第二个执行任务。

**终端 A：启动环境**

```bash
cd ~/homework4/drone_ws
./run_sim.sh --x 5.0 --y 4.0
```

参数 `--x/--y` 是降落板在 Gazebo 世界中的位置（与 MAVROS 本地 ENU 坐标一致，原点为出生点）。
脚本会依次启动 PX4 + Gazebo、放好降落板、相机桥接、目标检测和 MAVROS，等全部就绪后打印任务命令。
日志在 `logs/`，`Ctrl+C` 结束全部程序。

其它选项：`--headless` 不显示 Gazebo 窗口，`--no-target` 不放降落板，`--size` 改降落板边长。

**终端 B：执行任务**

```bash
source /opt/ros/humble/setup.bash
source ~/homework4/drone_ws/install/setup.bash
ros2 run course_uav drone_mission --ros-args -p target_x:=5.0 -p target_y:=4.0
```

`target_x/target_y` 必须和终端 A 里的坐标一致。它们只用于计算误差、写入结果，
**不参与控制**，目标是靠相机自己找的，所以统计出的指标是可信的。

无人机降落并上锁后程序自动退出，打印 `[RESULT]` 并把结果追加到 `results/missions.csv`。

## 节点说明

| 程序 | 作用 | 订阅 | 发布 / 服务 |
|---|---|---|---|
| `gz_image_bridge` | Gazebo 图像转 ROS 2 | Gazebo 相机话题 | `/camera/image_raw` |
| `target_detector` | 红色目标检测 | `/camera/image_raw` | `/target/offset`、`/target/debug_image` |
| `spawn_target` | 放降落板（运行一次即退出） | — | Gazebo `/world/default/create` |
| `drone_mission` | 完整任务 | `/state`、`/local_position/pose`、`/target/offset` | `/setpoint_position/local`、`/set_mode`、`/cmd/arming` |
| `offboard_demo` | 只飞航点的最小示例 | 同上（无目标） | 同上 |
| `eval_mission` | 统计结果 | — | 输出 Markdown |

常用参数（`--ros-args -p 名字:=值`）：

- `target_detector`：`image_topic`、`min_area_ratio`（默认 0.001）、`publish_debug`
- `gz_image_bridge`：`gz_topic`、`ros_topic`、`frame_id`
- `drone_mission`：`target_x`、`target_y`、`success_radius`（默认 0.5 m）、`result_file`

搜索航点和高度在 `drone_mission.py` 开头的 `SEARCH_WAYPOINTS` / `SEARCH_ALT` 里改，
航点在 `offboard_demo.py` 开头的 `WAYPOINTS` 里改（注意：改的是源码，改完要重新 `colcon build`）。

看检测效果：

```bash
ros2 run rqt_image_view rqt_image_view /target/debug_image
```

## 指标与统计

```bash
ros2 run course_uav eval_mission --output results/summary.md
```

输出 Markdown 表格：识别成功率、任务成功率、降落完成率、降落误差（平均/中位/最大）、
目标定位误差、搜索耗时、航点平均误差、任务总耗时，以及逐次结果和失败原因。

`results/missions.csv` 每行一次任务，字段：

`time, found, landed, success, search_time_s, total_time_s, wp_err_mean_m,
target_true_x, target_true_y, target_est_x, target_est_y, est_err_m,
land_x, land_y, land_err_m, detections, land_reason`

- `success = 发现目标 且 完成降落 且 降落误差 ≤ success_radius`
- 没找到目标的试验 `search_time_s` 为空、`est_err_m` 为 `nan`，统计脚本会自动跳过

## 工程记录（踩过的坑）

1. **系统自带的 `ros_gz_bridge` 用不了**：它是针对 Fortress 编译的（`ldd` 可见链接
   `libignition-transport11`），PX4 用的是 Harmonic（`gz-transport13`），两者不通信。
   解决办法是用 Harmonic 的 Python 接口自己写了 `gz_image_bridge.py`，避免从源码编译 `ros_gz`，
   也不会影响课程原来的 Fortress 环境。
2. **不要卸载 Fortress**：会连带删掉 `ros-humble-ros-gz`、`turtlebot3-gazebo` 等 19 个包。
   两个版本可以共存。
3. **桥接节点一开始只有 5 fps**：rclpy 把 `bytes` 赋给 `Image.data` 会逐元素校验，
   1280×960 一帧约 0.17 s。改成 `array.array('B', ...)` 后约 1.5 ms，恢复到 30 fps。
4. **`ros2 run` 报 "No executable found"**：ament_python 包缺少 `setup.cfg`
   （`install-scripts=$base/lib/<包名>`）时，入口点会被装到 `bin/` 而不是 `lib/`。已补上。
5. **解锁被拒 "Resolve system health failures first"**：`health_report` 里是
   communication_links + system 两项，原因是没接地面站。设 `NAV_DLL_ACT 0` 解决，
   该参数已持久化在 `build/px4_sitl_default/rootfs/fs/parameters.bson`，重启不用再设。
6. **`guided_target: PositionTargetGlobal failed because no origin`**：来自 MAVROS 的
   `guided_target` 插件，本地坐标系 offboard 用不到，可以忽略。
7. **网络**：GitHub 的 git 连接不稳定（TLS/HTTP2），克隆失败时改用 codeload 下载 tarball 再
   本地建仓库；PX4 子模块用 `git config url."<本地路径>".insteadOf` 绕过。

## 待办

- [ ] 换不同位置多跑几次，凑够 6~10 组数据（至少一次放在搜索航点覆盖范围外，验证找不到目标时能正常降落）
- [ ] 计划书里的架构部分还写着 uXRCE-DDS/px4_msgs，实际用的是 MAVROS，需要同步
- [ ] 报告中的视频/截图素材
