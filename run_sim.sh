#!/usr/bin/env bash
# 一键启动仿真环境：PX4 + Gazebo、降落板、相机桥接、MAVROS、目标检测。
# 用法:
#   ./run_sim.sh --x 5 --y 4            # 在 Gazebo 坐标 (5, 4) 放降落板
#   ./run_sim.sh --x 5 --y 4 --headless # 不显示 Gazebo 窗口
#   ./run_sim.sh --no-target            # 不放降落板（只想飞航点时）
# 全部日志写到 logs/ 下。Ctrl+C 结束所有程序。
# 注意：不要用 set -u，ROS 的 setup.bash 会引用未定义变量而报错

PX4_DIR="$HOME/uav/PX4-Autopilot"
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# 本机 ~/uav 不存在时，回退到工作区内的 PX4（换机器不用改脚本）
for cand in "$WS_DIR/uav/PX4-Autopilot" "$WS_DIR/../uav/PX4-Autopilot"; do
  if [ ! -d "$PX4_DIR" ] && [ -d "$cand" ]; then
    PX4_DIR="$(cd "$cand" && pwd)"
    break
  fi
done
LOG_DIR="$WS_DIR/logs"
MODEL=gz_x500_mono_cam_down

# 跳过 PX4 的 Tools/check_submodules.sh：它会把 NuttX / gazebo-classic / tflite
# 等 SITL 用不到的子模块全部下载（1GB+）。这些子模块对本机型无影响。
export GIT_SUBMODULES_ARE_EVIL=1
# make 需要 ninja；pip --user 装的在 ~/.local/bin
export PATH="$HOME/.local/bin:$PATH"
# ccache 默认往 /run/user/<uid>/ccache-tmp 写，受限环境下会 Permission denied，直接关掉
export CCACHE_DISABLE=1
# ROS 2 默认往 ~/.ros/log 写，受限环境下会 PermissionError，改到工作区内
export ROS_HOME="$WS_DIR/logs/ros_home" ROS_LOG_DIR="$WS_DIR/logs/ros_log"
mkdir -p "$ROS_HOME" "$ROS_LOG_DIR"
# 不写 .pyc：/opt/ros 下不可写，受限环境会直接杀掉进程组
export PYTHONDONTWRITEBYTECODE=1

X=""; Y=""; SIZE=1.0; HEADLESS=0; USE_TARGET=1
while [ $# -gt 0 ]; do
    case "$1" in
        --x|--y|--size)
            if [ $# -lt 2 ] || [ -z "$2" ]; then echo "$1 缺少取值"; exit 1; fi
            case "$1" in
                --x) X="$2" ;;
                --y) Y="$2" ;;
                --size) SIZE="$2" ;;
            esac
            shift 2 ;;
        --headless) HEADLESS=1; shift ;;
        --no-target) USE_TARGET=0; shift ;;
        -h|--help) sed -n '2,7p' "$0"; exit 0 ;;
        *) echo "未知参数: $1"; exit 1 ;;
    esac
done
if [ "$USE_TARGET" = 1 ] && { [ -z "$X" ] || [ -z "$Y" ]; }; then
    echo "缺少 --x / --y（放降落板的位置），或加 --no-target 表示不放"; exit 1
fi

# ---------- 环境检查 ----------
[ -d "$PX4_DIR" ] || { echo "找不到 PX4: $PX4_DIR"; exit 1; }
[ -f "$WS_DIR/install/setup.bash" ] || {
    echo "还没编译，先执行: cd $WS_DIR && colcon build"; exit 1; }

source /opt/ros/humble/setup.bash
source "$WS_DIR/install/setup.bash"
mkdir -p "$LOG_DIR"

PIDS=()
start_bg() {  # $1=日志名, 其余=命令。用 setsid 单独成组，方便整组结束
    local name="$1"; shift
    echo "  启动 $name ..."
    # stdin 保持打开：PX4 的 pxh 交互 shell 在 stdin 读到 EOF 时会疯狂刷提示符，
    # 几分钟就能把 px4.log 写到 1GB。用 tail -f /dev/null 当"永不结束的空输入"。
    setsid "$@" < <(tail -f /dev/null) >"$LOG_DIR/$name.log" 2>&1 &
    PIDS+=($!)
}

cleanup() {
    echo ""
    echo "结束所有程序 ..."
    for pid in "${PIDS[@]}"; do
        kill -TERM -"$pid" 2>/dev/null
    done
    sleep 1
    for pid in "${PIDS[@]}"; do
        kill -KILL -"$pid" 2>/dev/null
    done
    echo "日志在 $LOG_DIR/"
}
# EXIT 时统一清理；INT/TERM 必须显式退出，否则脚本会继续跑完等待循环
trap cleanup EXIT
trap 'echo; echo "收到中断信号"; exit 130' INT TERM

# $1=描述 $2=超时秒 $3=日志名(检查该程序是否已退出) 其余=检查命令
wait_for() {
    local what="$1" timeout="$2" log="$3"; shift 3
    local i=0
    while [ $i -lt "$timeout" ]; do
        if "$@" >/dev/null 2>&1; then return 0; fi
        if [ -n "$log" ] && [ -f "$LOG_DIR/$log.log" ] && \
           grep -qE 'PX4 Exiting|make: \*\*\*|process has died|Traceback' "$LOG_DIR/$log.log"; then
            echo "「$what」未就绪，但 $log.log 显示程序已退出，末尾内容："
            tail -n 15 "$LOG_DIR/$log.log"
            return 1
        fi
        sleep 1; i=$((i + 1))
    done
    echo "等待「$what」超时（${timeout}s），请看 $LOG_DIR/"; return 1
}

# ---------- 1. PX4 + Gazebo ----------
echo "[1/4] 启动 PX4 + Gazebo ($MODEL) ..."
cd "$PX4_DIR" || exit 1
# PX4 的 pxh 交互 shell 读 stdin：给一个永远不结束的 FIFO，
# 既避免读到 EOF 后疯狂刷提示符（几分钟能把日志写到 1GB），
# 又能让脚本/人往里面发命令，例如 param set NAV_DLL_ACT 0
PX4_STDIN="$LOG_DIR/px4.stdin"
rm -f "$PX4_STDIN"; mkfifo "$PX4_STDIN"
setsid tail -f /dev/null > "$PX4_STDIN" 2>/dev/null &
PIDS+=($!)
if [ "$HEADLESS" = 1 ]; then
    setsid env HEADLESS=1 make px4_sitl "$MODEL" < "$PX4_STDIN" >"$LOG_DIR/px4.log" 2>&1 &
else
    setsid make px4_sitl "$MODEL" < "$PX4_STDIN" >"$LOG_DIR/px4.log" 2>&1 &
fi
PIDS+=($!)
cd "$WS_DIR" || exit 1
check_world() { gz service -l 2>/dev/null | grep -q '/world/default/create'; }
wait_for "Gazebo 世界" 180 px4 check_world || exit 1
echo "      Gazebo 已就绪"
# 没有地面站时 PX4 会以"无 GCS 连接"拒绝解锁，NAV_DLL_ACT=0 关掉该检查
echo "param set NAV_DLL_ACT 0" > "$PX4_STDIN" 2>/dev/null

# ---------- 2. 降落板 ----------
if [ "$USE_TARGET" = 1 ]; then
    echo "[2/4] 在 ($X, $Y) 放降落板 ..."
    if ! ros2 run course_uav spawn_target --x "$X" --y "$Y" --size "$SIZE"; then
        echo "      降落板生成失败，见上方提示"; exit 1
    fi
else
    echo "[2/4] 跳过降落板"
fi

# ---------- 3. 桥接、检测器、MAVROS ----------
echo "[3/4] 启动相机桥接、目标检测、MAVROS ..."
start_bg bridge ros2 run course_uav gz_image_bridge
start_bg detector ros2 run course_uav target_detector
start_bg mavros ros2 launch mavros px4.launch fcu_url:=udp://:14540@127.0.0.1:14580

# 不用 ros2 topic list（依赖 daemon，可能不返回），直接看 MAVROS 自己的连接日志
check_mavros() { grep -q 'Got HEARTBEAT, connected' "$LOG_DIR/mavros.log" 2>/dev/null; }
wait_for "MAVROS 连接" 90 mavros check_mavros || exit 1

# ---------- 4. 就绪 ----------
echo "[4/4] 环境就绪"
cat <<EOF

  另开一个终端执行任务（target_x/y 要与降落板位置一致）：
    source /opt/ros/humble/setup.bash
    source $WS_DIR/install/setup.bash
    ros2 run course_uav drone_mission --ros-args -p target_x:=$X -p target_y:=$Y

  查看画面：ros2 run rqt_image_view rqt_image_view /target/debug_image
  实时日志：tail -f $LOG_DIR/mavros.log
  按 Ctrl+C 结束全部程序。

EOF

wait
