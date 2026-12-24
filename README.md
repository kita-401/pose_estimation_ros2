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

## T字管の位置合わせ（SVD）のしくみ

T字管の位置合わせ（`pose_estimation_ros2/masknet.py` の `register`）では，SVD（特異値分解）で点群の「向き」を 3 本の軸として
取り出し，モデルと計測の軸を重ねる．

### 1. 何を求めるか

- **モデル**：T字管の形の点群（向きと位置は決まっている）
- **計測**：カメラで見えた T字管の点群（向きと位置は分からない）

モデルをどれだけ回して（回転 R），どれだけずらせば（平行移動 t）計測に重なるかを求める．これが部品の姿勢．

### 2. 位置（平行移動）は重心で決める

両方の点群の重心（全点の座標の平均）を求め，重心どうしを重ねる．両方の点群から重心を引いて，原点を中心にした点群にしておく．
残るのは回転だけになる．

### 3. 向き（回転）は SVD で決める

原点のまわりに散らばった点の集まりとして見ると，T字管は主管の方向にいちばん長く，枝管の方向に 2 番目に長く，
管の太さの方向には少ししか散らばらない．この「散らばりが大きい方向」を大きい順に 3 本求めるのが主成分分析で，計算に SVD を使う．
点の座標を並べた行列（N 点 × 3）を SVD すると，次の 3 つに分かれる．

> 点群の行列 = U × S × Vᵀ

- **V の 3 本の列**：散らばりの方向（第 1 軸，第 2 軸，第 3 軸）
- **S の値**：その方向にどれだけ散らばっているか（大きい順）

SVD は，点群から「この物体はどちらを向いているか」を表す 3 本の直交する軸を取り出す道具になる（コードでは `np.linalg.svd`）．
モデルの軸 Tv と計測の軸 Sv を求め，第 1 軸どうし・第 2 軸どうしを重ねる回転を作る．

> 回転 R ＝ Sv × Tvᵀ

本の背表紙の向きと表紙の向きをそろえれば本の置き方が決まるのと同じ．

### 4. 軸の向きの符号は 4 通り試す

SVD で分かるのは軸の方向だけで，矢印がどちら向きか（+ か −）は分からない（主管の軸は左向きでも右向きでも同じ軸）．
3 本の軸の ± の組み合わせのうち，右手系を保つ（鏡に映した形にならない）のは 4 通り．
4 つの候補の回転でそれぞれモデルを計測に重ね，計測点のうち 1 cm 以内にモデルの点がある割合（fitness）が最も高いものを答えにする．

### 5. MaskNet が必要な理由

カメラに写るのは部品の手前の面だけで，奥や下に隠れた部分はない．一方モデルは全周そろっている．
そのまま SVD をすると，半分しか見えていない点群の軸と全周の点群の軸を比べることになり，散らばり方が違うので軸がずれる．
そこで先に MaskNet（学習済みのネットワーク）で，モデルのうち見えている部分に対応する点だけを残す．
削ったモデルと計測点群は同じ範囲を写しているので，SVD の軸がそろいやすくなる．

### まとめ

| 手順 | 使うもの | 決まるもの |
|---|---|---|
| MaskNet でモデルを見えている部分に削る | 学習済みネットワーク | 比べる範囲をそろえる |
| 重心を合わせる | 平均 | 位置（平行移動） |
| SVD で 3 本の軸を取り出して重ねる | 主成分分析（SVD） | 向き（回転）の候補 |
| 符号の 4 通りから選ぶ | fitness（1 cm 以内の割合） | 最終的な回転 |

答えが式で一度に求まり（繰り返し計算がない），1 個あたり約 2 ms と速い．一方，軸の長さが近い物体（球に近い形）や，
見えている部分が少なく軸がはっきりしない部品は苦手．そのため野球ボールは SVD ではなく縫い目の模様の照合で向きを決めている．

参考：ICP（反復して位置合わせを詰める方法）の中でも，対応点どうしから最適な回転を求める計算に SVD が使われる（Kabsch 法）．
このノードは ICP を使わないので，SVD を使うのは上の主成分分析の部分だけ．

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
