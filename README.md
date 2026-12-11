# pose_estimation_ros2

セグメントした部品ごとのマスクから 6 自由度の姿勢を求め，TF として配信する ROS 2 ノード．
バラ積みの T字管と野球ボールに対応する．

処理は `mask_reconstruction` の実機ノード（`scripts/live_pose_node.py`）を推奨の設定（`scripts/start_live.sh`：
`--registration masknet --track-ids --pipe-kalman --symmetric-color --symmetric-kalman`）で動かしたときと同じで，
必要な部分だけを `pose_estimation_ros2/` に取り出している．評価用のシーン 7（T字管）で，元のモジュールで同じ手順を組んだものと
カルマンフィルタの更新を含めて姿勢が完全に一致することを確かめている（ボールの縫い目の照合は GPU の計算で毎回わずかに
結果が変わる．元のコード同士でも回転が 0.1〜0.3° 違い，位置は同じ）．

## 全体の流れ

```
lingbot_depth_ros2/camera_node ──> /camera/color/image_raw, /camera/color/camera_info, /camera/aligned_depth/image_raw
lingbot_depth_ros2/refine_node ──> /camera/refined_depth/image_raw（keep_size:=false で 840×476）
fragment_merge_seg_ros2/seg_node ─> /segmentation/labels（ID 追跡つき）
pose_estimation_ros2/pose_node ──> /tf（part_<ID>），/pose/overlay，/pose/model_points
```

- [lingbot_depth_ros2](https://github.com/kita-401/lingbot_depth_ros2)：カメラノードと深度補完ノード
- [fragment_merge_seg_ros2](https://github.com/kita-401/fragment_merge_seg_ros2)：セグメントノード

## トピック

| 向き | トピック | 型 | 内容 |
|---|---|---|---|
| 購読 | `/segmentation/labels` | Image（16UC1） | ラベル画像（0 は背景，部品は ID + 1） |
| 購読 | `/camera/color/image_raw` | Image（bgr8） | カラー画像 |
| 購読 | `/camera/color/camera_info` | CameraInfo | カラーカメラの内部パラメータ |
| 購読 | `/camera/aligned_depth/image_raw` | Image（16UC1） | 生の深度 [mm]（T字管の点群に使う） |
| 購読 | `/camera/refined_depth/image_raw` | Image（16UC1） | 補完後の深度 [mm]（ボールの点群に使う） |
| 配信 | `/tf` | TF | `camera_color_optical_frame` → `part_<ID>`（モデル座標 → カメラ座標）．最新の推定を 10 Hz で配信し続ける |
| 配信 | `/pose/overlay` | Image（bgr8） | マスクの輪郭・投影したモデル点・座標軸（X 赤，Y 緑，Z 青）・ID．姿勢のない部品は灰色の輪郭 |
| 配信 | `/pose/model_points` | PointCloud2 | 推定姿勢に置いたモデル点群（カメラ座標，部品ごとに色分け） |

5 つの入力は同じ時刻印のものをそろえて使う．カラー画像・深度はラベル画像の解像度（840×476）に縮小する．
処理が追いつかないときは古いフレームを捨てる．`part_<ID>` の ID はセグメントノードの追跡 ID．

## 処理

1. ラベル画像を部品ごとのマスクに分ける
2. マスクごとに生の深度から点群を作る（マスクを 3 px 収縮，深度 0.1〜2 m）．100 点未満なら推定しない
3. 部品 1 個より大きいマスク（見えている実面積か主軸方向の長さが，CAD モデルの値の 1.3 倍超）は推定しない
4. マスクの外形の円形度 4πA/P² が 0.78 以上 → **野球ボール**
   - 補完後の深度から色付き点群を作る（0.3 mm で間引き）
   - 半径既知（36.6 mm）の球を当てはめて中心（位置）を求める
   - 色の境界（上位 10%）を中心からの方向にし，球全体のモデルの縫い目と 3 自由度の回転を探索する（4 万通り → 細かく）
   - 縫い目には 180° 回すと重なる軸が 3 本あるので，同じに見える 4 姿勢のうちモデルの z 軸（青）がカメラの奥を最も向くもの
5. それ以外 → **T字管**
   - 2 mm で間引き，統計的外れ値除去．点数が全周モデルの 25% 未満（奥に隠れている）なら推定しない
   - MaskNet で全周モデルを見えている部分に削り，削ったモデルと計測点群の主成分で回転の候補を作り（軸の符号 4 通り），
     fitness（1 cm 以内の割合）が最も高いものを採用する（ICP なし）
6. ID ごとにカルマンフィルタで平滑化する（回転は SO(3) の誤差状態カルマンフィルタ．T字管は幹の軸まわりの 180°，
   ボールは縫い目の対称性を同一視．回転 30° 以上の飛びは外れ値として捨て，3 回続いたら合わせ直す）

## モデルの座標系

- T字管（`models/t_pipe_full.pcd`，単位 m）：原点は主管の中心軸上で枝管と交わる点，x＝主管の軸，y＝枝管の向き，
  z＝T字の面に垂直．幹の軸（y）まわりに 180° 回した姿勢は形が同じなので，x・z の向きはどちらにもなりうる
- 野球ボール（`models/ball_ycb_ref.pcd`，半径 36.6 mm）：原点は球の中心

## パラメータ

| 名前 | 既定 | 内容 |
|---|---|---|
| `masknet_dir` | （空） | MaskNet の `network.py` と `checkpoint/` の場所．空なら `third_party/MaskSVD`（`fetch_masknet.sh` の既定の保存先） |
| `enable_ball` | true | 円形度でボールを判定する．false ならすべて T字管として扱う |
| `pipe_kalman`, `ball_kalman` | true, true | ID ごとのカルマンフィルタ |
| `max_size_ratio` | 0.3 | CAD の (1 + この値) 倍より大きいマスクは推定しない（0 で判定しない） |
| `pipe_model`, `ball_model` | （空） | モデル点群．空なら `models/` のもの |
| `device` | （空） | 空なら cuda があれば cuda |

## 必要なもの

- ROS 2 Humble（tf2_ros，message_filters）
- Python 3.10，PyTorch（CUDA），Open3D，OpenCV，SciPy，NumPy
- MaskNet のネットワーク定義と重み：`bash scripts/fetch_masknet.sh`（Iwaiy/MaskSVD から `third_party/MaskSVD/` に取得する）
- 上流のノード：lingbot_depth_ros2，fragment_merge_seg_ros2

## 使い方

```bash
bash scripts/fetch_masknet.sh                        # 最初に 1 回
bash scripts/run.sh                                  # カメラ・深度補完・セグメント・姿勢推定をまとめて起動
bash scripts/run.sh -p enable_ball:=false            # T字管だけ
NUM_TOKENS=2400 FASTSAM_WEIGHTS=/path/to/FastSAM-s.pt bash scripts/run.sh
```

`run.sh` は conda の環境（既定 `vlm_rag`）のまま動かし，3 つのリポジトリと `lingbot-depth` が同じ階層にあるものとする
（`LINGBOT_ROS_DIR`，`SEG_ROS_DIR`，`LINGBOT_DIR` で変えられる）．

colcon でビルドして launch で起動する（上流のノードは別に起動する）：

```bash
colcon build --packages-select pose_estimation_ros2
source install/setup.bash
ros2 launch pose_estimation_ros2 pose.launch.py masknet_dir:=/path/to/MaskSVD
```

## 処理時間の目安

RTX 3070，840×476．姿勢推定ノードの 1 フレームあたり，ボール 1 個（＋推定しないマスク 5〜6 個）で約 190 ms．
4 つのノードは同じ GPU で並行して動く（深度補完 約 400 ms，セグメント 約 300 ms／フレーム）．

## 出典

- MaskNet のネットワーク定義と重み：[Iwaiy/MaskSVD](https://github.com/Iwaiy/MaskSVD)（コミット 4aff169）．
  ライセンスの記載がないため，このリポジトリには含めず `scripts/fetch_masknet.sh` で取得する
- T字管のモデル（`models/t_pipe_full.pcd`）：Iwaiy/MaskSVD の `TNUTEJN016_10000.pcd` と同じファイル
- 野球ボールのモデル（`models/ball_ycb_ref.pcd`）：[YCB Object and Model Set](https://www.ycbbenchmarks.com/) の
  055_baseball から作成し，軸の向きを実物の置き方に合わせたもの（YCB のモデルは CC BY 4.0）
