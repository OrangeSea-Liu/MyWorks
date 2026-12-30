#!/usr/bin/env bash
# 一键工程化启动脚本（借鉴 VisbotOWL visquad.sh）
# 用法：
#   ./flight/run_flight.sh demo          # 桌面/地面看图演示（香橙派本机开 RViz）
#   ./flight/run_flight.sh demo-remote   # 香橙派只跑算法，方便笔记本连 Wi-Fi 开丝滑 RViz
#   ./flight/run_flight.sh fly           # 实飞保底模式（PX4 内置位置环 + 高度限幅 + 超时悬停）
#   ./flight/run_flight.sh fly-px4ctrl   # 实飞 px4ctrl 姿态控制模式
# 可在模式后追加任意 roslaunch 参数覆盖，例如：
#   ./flight/run_flight.sh fly radar_en:=false rviz:=true

set -eo pipefail

ROOT_DIR="/home/orangepi/MyWorks"
LOG_ROOT="${ROOT_DIR}/logs/flight"
KEEP_RUNS=5

MODE="${1:-help}"
if [[ $# -gt 0 ]]; then
  shift
fi

print_help() {
  cat <<'EOF'
用法: ./flight/run_flight.sh <模式> [额外 roslaunch 参数...]

模式:
  demo          桌面/地面看图演示 (rviz=true, goal_height=0.5, obstacles_inflation=0.30, 无飞控/毫米波)
  demo-remote   同 demo 但本机不开 RViz，自动打印地面站电脑直连 RViz 命令
  fly           实飞保底模式 (PX4 位置环 px4_pos + 高度限幅 + 超时悬停, 默认关毫米波/ToF, rviz=false)
  fly-px4ctrl   实飞 px4ctrl 姿态控制模式 (ctrl_mode=px4ctrl, 默认关毫米波/ToF, rviz=false)

示例:
  ./flight/run_flight.sh demo
  ./flight/run_flight.sh demo-remote
  ./flight/run_flight.sh fly
  ./flight/run_flight.sh fly radar_en:=true   # 需要毫米波雷达融合时手动开启
EOF
}

if [[ "$MODE" == "-h" || "$MODE" == "--help" || "$MODE" == "help" ]]; then
  print_help
  exit 0
fi

# 1. 自动识别 Wi-Fi / 局域网 IP（避开 Mid-360 专用网口 192.168.1.221）
detect_lan_ip() {
  local ip=""
  for dev in wlan1 wlan0; do
    ip=$(ip -4 -o addr show dev "$dev" 2>/dev/null | awk '{print $4}' | cut -d/ -f1 | head -n1 || true)
    if [[ -n "$ip" ]]; then
      echo "$ip"
      return 0
    fi
  done
  ip=$(ip -4 -o addr show scope global 2>/dev/null | awk '{print $4}' | cut -d/ -f1 | grep -v '^192\.168\.1\.221$' | head -n1 || true)
  echo "${ip:-127.0.0.1}"
}

HOST_IP="$(detect_lan_ip)"
export ROS_MASTER_URI="http://${HOST_IP}:11311"
export ROS_IP="${HOST_IP}"
export ROS_HOSTNAME="${HOST_IP}"

# 2. 日志目录归档（保留最近 KEEP_RUNS 次）+ 防止 ~/.ros/log 爆盘
mkdir -p "$LOG_ROOT"
RUN_DIR="${LOG_ROOT}/run_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$RUN_DIR"
ln -sfn "$RUN_DIR" "${LOG_ROOT}/latest"

old_runs=$(ls -1dt "${LOG_ROOT}"/run_* 2>/dev/null | tail -n +$((KEEP_RUNS + 1)) || true)
if [[ -n "$old_runs" ]]; then
  echo "$old_runs" | xargs rm -rf
fi

# 加载 ROS 环境
source /opt/ros/noetic/setup.bash
source "${ROOT_DIR}/devel/setup.bash"

if [[ -d "${HOME}/.ros/log" ]]; then
  ros_log_mb=$(du -sm "${HOME}/.ros/log" 2>/dev/null | awk '{print $1}' || echo 0)
  if [[ "${ros_log_mb:-0}" -gt 500 ]]; then
    echo "[run_flight] ~/.ros/log 已达 ${ros_log_mb} MB，自动清理旧日志..."
    rosclean purge -y >/dev/null 2>&1 || true
  fi
fi

# 3. 组装模式参数
LAUNCH_ARGS=()
case "$MODE" in
  demo)
    LAUNCH_ARGS=(
      "rviz:=true"
      "start_px4:=false"
      "radar_en:=false"
      "goal_height:=0.5"
      "obstacles_inflation:=0.30"
    )
    ;;
  demo-remote)
    LAUNCH_ARGS=(
      "rviz:=false"
      "start_px4:=false"
      "radar_en:=false"
      "goal_height:=0.5"
      "obstacles_inflation:=0.30"
    )
    ;;
  fly)
    LAUNCH_ARGS=(
      "rviz:=false"
      "start_px4:=true"
      "ctrl_mode:=px4_pos"
      "radar_en:=false"
      "goal_height:=1.0"
      "obstacles_inflation:=0.48"
    )
    ;;
  fly-px4ctrl)
    LAUNCH_ARGS=(
      "rviz:=false"
      "start_px4:=true"
      "ctrl_mode:=px4ctrl"
      "radar_en:=false"
      "goal_height:=1.0"
      "obstacles_inflation:=0.48"
    )
    ;;
  *)
    echo "[ERROR] 未知模式: $MODE"
    print_help
    exit 1
    ;;
esac

echo "============================================================"
echo "  模式        : ${MODE}"
echo "  ROS_MASTER  : ${ROS_MASTER_URI}"
echo "  日志目录    : ${RUN_DIR}"
echo "  启动参数    : ${LAUNCH_ARGS[*]} $*"
if [[ "$MODE" != "demo" ]]; then
  echo "  地面站 RViz : export ROS_MASTER_URI=${ROS_MASTER_URI} && export ROS_IP=<电脑IP> && rviz -d flight/ego_live.rviz"
fi
echo "============================================================"

# 4. 启动并同步保存终端日志，Ctrl+C 干净退出
cd "$ROOT_DIR"
exec > >(tee -a "${RUN_DIR}/launch.log") 2>&1
exec roslaunch "${ROOT_DIR}/flight/fastlio_ego_live.launch" "${LAUNCH_ARGS[@]}" "$@"
