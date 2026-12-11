#!/usr/bin/env bash
# T字パイプの姿勢推定で使う MaskNet のネットワーク定義と学習済みの重みを，Iwaiy/MaskSVD から取得する．
# このリポジトリには含めていない（Iwaiy/MaskSVD にはライセンスの記載がないため）．
#   bash scripts/fetch_masknet.sh                 # third_party/MaskSVD/ に保存
#   bash scripts/fetch_masknet.sh /path/to/dir    # 保存先を指定（ノードの masknet_dir に同じ場所を渡す）
set -e
cd "$(dirname "$0")/.."
DEST="${1:-third_party/MaskSVD}"
COMMIT=4aff169a120bfbf25659602f80d2ab79aa75df7a   # 動作を確かめた版（2024-12-10）
BASE="https://raw.githubusercontent.com/Iwaiy/MaskSVD/$COMMIT"
mkdir -p "$DEST/checkpoint"
curl -fL -o "$DEST/network.py" "$BASE/network.py"
curl -fL -o "$DEST/checkpoint/model_weight_epoch300_batchsize32_plane.pth" \
    "$BASE/checkpoint/model_weight_epoch300_batchsize32_plane.pth"
echo "保存しました：$DEST"
