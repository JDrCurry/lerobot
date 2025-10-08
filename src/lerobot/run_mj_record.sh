#!/usr/bin/env bash
# 用法：（默认直接删除重名的数据集，请注意备份！）
# /home/b760m/workspace/lerobot/src/lerobot/run_mj_record.sh --dataset 数据集名称 --lang-instr "自然语言指令" --num-episodes 50 --episode-time 30 --reset-time 7 --delay 5 --force-delete
# 或：
# /home/b760m/workspace/lerobot/src/lerobot/run_mj_record.sh

set -euo pipefail

# Try to detect conda base to allow 'conda activate' in non-interactive shells
PREPEND=""
if command -v conda >/dev/null 2>&1; then
  if CONDA_BASE=$(conda info --base 2>/dev/null); then
    if [ -n "$CONDA_BASE" ]; then
      PREPEND="source '$CONDA_BASE/etc/profile.d/conda.sh' && "
    fi
  fi
fi

# 解析命令行参数
DATASET=""
FORCE_DELETE=false
LANG_INSTR=""
NUM_EPISODES=""
EPISODE_TIME=""
RESET_TIME=""
DELAY=""
while [[ $# -gt 0 ]]; do
  case $1 in
    --dataset)
      DATASET="$2"
      shift 2
      ;;
    --force-delete)
      FORCE_DELETE=true
      shift
      ;;
    --lang-instr)
      LANG_INSTR="$2"
      shift 2
      ;;
    --num-episodes)
      NUM_EPISODES="$2"
      shift 2
      ;;
    --episode-time)
      EPISODE_TIME="$2"
      shift 2
      ;;
    --reset-time)
      RESET_TIME="$2"
      shift 2
      ;;
    --delay)
      DELAY="$2"
      shift 2
      ;;
    *)
      echo "未知选项: $1"
      echo "用法: $0 [--dataset DATASET] [--force-delete] [--lang-instr INSTR] [--num-episodes NUM] [--episode-time SEC] [--reset-time SEC] [--delay SEC]"
      exit 1
      ;;
  esac
done

# 交互输入参数（如果未提供）
if [ -z "$DATASET" ]; then
  read -rp "数据集名称（如 set-mj-2025-10-3）： " DATASET
fi
if [ -z "$LANG_INSTR" ]; then
  read -rp "自然语言指令（如 Pick up the black pen and place it into the bowl）： " LANG_INSTR
fi
if [ -z "$NUM_EPISODES" ]; then
  read -rp "采集集数（如 50）： " NUM_EPISODES
fi
if [ -z "$EPISODE_TIME" ]; then
  read -rp "每集时长（秒，默认5）： " EPISODE_TIME
  EPISODE_TIME=${EPISODE_TIME:-5}
fi
if [ -z "$RESET_TIME" ]; then
  read -rp "重置时长（秒，默认5）： " RESET_TIME
  RESET_TIME=${RESET_TIME:-5}
fi
if [ -z "$DELAY" ]; then
  read -rp "延迟启动仿真终端的秒数（默认5）： " DELAY
  DELAY=${DELAY:-5}
fi

ROOT_DIR="/home/b760m/workspace/lerobot"
PY_SCRIPT="$ROOT_DIR/src/lerobot/record_simulation.py"
SCENE_SCRIPT="/home/b760m/workspace/Isaac-GR00T/lerobot_simulation_scene/mj_scene.py"

# 检查数据集文件夹
RED='\033[0;31m'
NC='\033[0m' # No Color

while true; do
  if [ -d ~/.cache/huggingface/lerobot/$DATASET ]; then
    if $FORCE_DELETE; then
      echo -e "${RED}删除现有文件夹 ~/.cache/huggingface/lerobot/$DATASET${NC}"
      rm -rf ~/.cache/huggingface/lerobot/$DATASET
      break
    else
      echo -e "${RED}警告：~/.cache/huggingface/lerobot/$DATASET 已存在，建议先备份或删除！${NC}"
      read -p '是否删除现有文件夹？ (y/n): ' choice
      case "$choice" in
        y|Y )
          rm -rf ~/.cache/huggingface/lerobot/$DATASET
          break
          ;;
        n|N )
          read -rp "重新输入数据集名称： " DATASET
          ;;
        * )
          echo -e "${RED}无效选择，退出。${NC}"
          exit 1
          ;;
      esac
    fi
  else
    break
  fi
done

echo '检测串口...'
ls /dev/ttyACM* || true
echo '设置串口权限...'
sudo chmod 666 /dev/ttyACM* || true
echo '准备完毕，按回车启动录制和仿真两个终端...'
read -r _

# 检测终端模拟器
TERMINAL=""
if command -v gnome-terminal >/dev/null 2>&1; then
  TERMINAL=gnome-terminal
elif command -v xfce4-terminal >/dev/null 2>&1; then
  TERMINAL=xfce4-terminal
elif command -v konsole >/dev/null 2>&1; then
  TERMINAL=konsole
elif command -v xterm >/dev/null 2>&1; then
  TERMINAL=xterm
else
  echo "未找到受支持的终端模拟器（gnome-terminal/xfce4-terminal/konsole/xterm）。"
  echo "请手动运行以下命令："
  echo "采集：conda activate lerobot2 && python $PY_SCRIPT ..."
  echo "仿真：conda activate lemj && python $SCENE_SCRIPT --receiveAction True --sendObs True"
  exit 1
fi

# 生成wrapper脚本
# 先清理可能的残留进程
pkill -f "mj_scene.py" || true
pkill -f "record_simulation.py" || true
sleep 2

WRAP1=$(mktemp /tmp/lerobot_record_XXXXXX.sh)
WRAP2=$(mktemp /tmp/lerobot_scene_XXXXXX.sh)
cat > "$WRAP1" <<EOF
#!/usr/bin/env bash
cd "$ROOT_DIR/src/lerobot"
$PREPEND conda activate lerobot2 && python record_simulation.py \
  --robot.type=my_custom_robot \
  --robot.host=127.0.0.1 \
  --robot.observation_port=65435 \
  --robot.articulation_port=65433 \
  --robot.id=my_awesome_follower_arm \
  --robot.cameras='{wrist: {type: opencv, index_or_path: 0, width: 640, height: 480, fps: 30}, front: {type: opencv, index_or_path: 2, width: 640, height: 480, fps: 30}, side: {type: opencv, index_or_path: 1, width: 640, height: 480, fps: 30}}' \
  --teleop.type=so101_leader \
  --teleop.port=/dev/ttyACM0 \
  --display_data=true \
  --dataset.repo_id=${DATASET}/ \
  --dataset.num_episodes=${NUM_EPISODES} \
  --dataset.single_task="${LANG_INSTR}" \
  --dataset.push_to_hub=false \
  --dataset.episode_time_s=${EPISODE_TIME} \
  --dataset.reset_time_s=${RESET_TIME}
EOF
chmod +x "$WRAP1"
cat > "$WRAP2" <<EOF
#!/usr/bin/env bash
$PREPEND conda activate lemj && python "$SCENE_SCRIPT" --receiveAction True --sendObs True
EOF
chmod +x "$WRAP2"

PIDS=()

# 打开第一个终端
echo "正在打开数据采集终端..."
case "$TERMINAL" in
  gnome-terminal)
    gnome-terminal -- bash -lc "$WRAP1" &
    PIDS+=("$!")
    ;;
  xfce4-terminal)
    xfce4-terminal -e "bash -lc $WRAP1" &
    PIDS+=("$!")
    ;;
  konsole)
    konsole -e bash -lc "$WRAP1" &
    PIDS+=("$!")
    ;;
  xterm)
    xterm -e "bash -lc $WRAP1" &
    PIDS+=("$!")
    ;;
esac

sleep "$DELAY"

# 打开第二个终端
echo "正在打开仿真场景终端..."
case "$TERMINAL" in
  gnome-terminal)
    gnome-terminal -- bash -lc "$WRAP2" &
    PIDS+=("$!")
    ;;
  xfce4-terminal)
    xfce4-terminal -e "bash -lc $WRAP2" &
    PIDS+=("$!")
    ;;
  konsole)
    konsole -e bash -lc "$WRAP2" &
    PIDS+=("$!")
    ;;
  xterm)
    xterm -e "bash -lc $WRAP2" &
    PIDS+=("$!")
    ;;
esac

echo "全部已启动。按 ESC 或 q 或 Ctrl+C 可一键关闭所有相关终端。"

cleanup() {
  echo "正在关闭所有相关终端..."
  # 首先杀掉主要进程
  pkill -f "record_simulation.py" || true
  pkill -f "mj_scene.py" || true
  sleep 1
  for pid in "${PIDS[@]}"; do
    if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
      kill "$pid" 2>/dev/null || true
      # 递归杀死子进程
      descendants=$(pgrep -a -P "$pid" | awk '{print $1}' || true)
      if [ -n "$descendants" ]; then
        kill -9 $descendants 2>/dev/null || true
      fi
      kill -9 "$pid" 2>/dev/null || true
    fi
  done
  rm -f "$WRAP1" "$WRAP2"
  exit 0
}

trap cleanup INT TERM

# 监听 ESC/q
while true; do
  if read -rsn1 -t 0.5 key < /dev/tty; then
    if [ "$key" = $'\e' ] || [ "$key" = "q" ]; then
      echo "检测到按键，正在关闭..."
      cleanup
      break
    fi
  fi
done