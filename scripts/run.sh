#!/usr/bin/env bash
# カメラ・深度補完（lingbot_depth_ros2），セグメント（fragment_merge_seg_ros2），姿勢推定のノードを conda の環境のまま起動する．
#   bash scripts/run.sh                                   # 既定（conda 環境 vlm_rag．3 つのリポジトリは同じ階層）
#   bash scripts/run.sh -p enable_ball:=false             # 姿勢推定ノードのパラメータを付ける（T字パイプだけ）
#   NUM_TOKENS=2400 FASTSAM_WEIGHTS=/path/to/FastSAM-s.pt bash scripts/run.sh
# 先に bash scripts/fetch_masknet.sh で MaskNet の重みを取得しておくこと．終了は Ctrl+C
set -e
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source "$HOME/miniconda3/etc/profile.d/conda.sh"
conda activate "${CONDA_ENV:-vlm_rag}"
SRC="$(cd .. && pwd)"
LINGBOT_ROS_DIR="${LINGBOT_ROS_DIR:-$SRC/lingbot_depth_ros2}"
SEG_ROS_DIR="${SEG_ROS_DIR:-$SRC/fragment_merge_seg_ros2}"
LINGBOT_DIR="${LINGBOT_DIR:-$SRC/lingbot-depth}"
export PYTHONPATH="$PWD:$LINGBOT_ROS_DIR:$SEG_ROS_DIR:$PYTHONPATH"
python -m lingbot_depth_ros2.camera_node --ros-args --disable-external-lib-logs &
PIDS=($!)
python -m lingbot_depth_ros2.refine_node --ros-args --disable-external-lib-logs \
    -p lingbot_dir:="$LINGBOT_DIR" -p keep_size:=false -p num_tokens:="${NUM_TOKENS:-0}" &
PIDS+=($!)
python -m fragment_merge_seg_ros2.seg_node --ros-args --disable-external-lib-logs \
    -p fastsam_weights:="${FASTSAM_WEIGHTS:-FastSAM-s.pt}" &
PIDS+=($!)
trap 'kill -INT "${PIDS[@]}" 2>/dev/null' EXIT
python -m pose_estimation_ros2.pose_node --ros-args --disable-external-lib-logs "$@"
