"""部品ごとのマスクから姿勢を求める（ROS に依存しない部分）．

mask_reconstruction の実機ノード（scripts/live_pose_node.py）を，推奨の設定（scripts/start_live.sh：
--registration masknet --track-ids --pipe-kalman --symmetric-color --symmetric-kalman）で動かしたときと同じ処理：
  1. マスクごとに生の深度から点群を作る（マスクを 3 px 収縮）．点が 100 点未満なら推定しない
  2. 部品 1 個より大きいマスク（見えている面積か主軸方向の長さが CAD の 1.3 倍超）は推定しない
  3. マスクの外形の円形度が 0.78 以上 → 野球ボール：補完後の深度の色付き点群（0.3 mm で間引き）で，
     球の当てはめ（位置）と縫い目の照合（3 自由度の回転．球全体のモデル）．同じ縫い目に見える姿勢のうち青軸（z）が
     カメラの奥を最も向くもの
  4. それ以外 → T字パイプ：2 mm で間引き・外れ値除去．点数が全周モデルの 25% 未満なら推定しない．
     MaskNet で全周モデルを見えている部分に削り，主成分（符号 4 通り）で姿勢を求める（ICP なし）
  5. 部品の ID ごとにカルマンフィルタで平滑化する（T字パイプは幹の軸まわりの 180°，ボールは縫い目の対称性を同一視）
"""
import time
from dataclasses import dataclass, field

import numpy as np

from .cad_size import cad_size, principal_extent
from .color import CIRCULARITY_MIN, load_colored_model, mask_circularity, mask_to_colored_points
from .config import MODEL_DIR, PoseConfig
from .masknet import MaskSVD, MaskSVDConfig
from .pointcloud import enough_points, load_model, mask_to_points, preprocess
from .pose_filter import PoseFilterBank, half_turn_symmetry
from .sphere_seam_registration import SphereSeamRegistration


@dataclass
class Frame:
    rgb: np.ndarray     # BGR (H, W, 3)
    depth: np.ndarray   # uint16 (H, W) [mm]
    K: np.ndarray       # (3, 3)


@dataclass
class EstimatorParams:
    pipe_model: str = str(MODEL_DIR / "t_pipe_full.pcd")
    ball_model: str = str(MODEL_DIR / "ball_ycb_ref.pcd")
    masknet_dir: str = ""                  # 空なら masknet.DEFAULT_DIR（scripts/fetch_masknet.sh の既定の保存先）
    enable_ball: bool = True               # 円形度でボールを判定する（false ならすべて T字パイプとして扱う）
    circularity_min: float = CIRCULARITY_MIN
    max_size_ratio: float = 0.3            # CAD の (1 + この値) 倍より大きいマスクは推定しない（0 で判定しない）
    pipe_kalman: bool = True
    ball_kalman: bool = True
    kalman: dict = field(default_factory=lambda: dict(rot_std_deg=6.0, pos_std=0.002, rot_rate_deg=5.0,
                                                      pos_rate=0.005, gate_deg=30.0))
    sphere_switch_deg: float = 20.0


@dataclass
class PartPose:
    id: int
    kind: str            # "pipe" / "ball"
    T: np.ndarray        # (4, 4) モデル → カメラ．推定できなければ None
    reason: str = ""     # 推定しなかった理由（few_points / too_big / no_seam）


class PoseEstimator:
    def __init__(self, p: EstimatorParams = None, device=None):
        import torch
        self.p = p or EstimatorParams()
        self.device = device or ("cuda" if torch.cuda.is_available() else "cpu")
        self.pc = PoseConfig(model_path=self.p.pipe_model, ratio_model_path=self.p.pipe_model)
        self.model = load_model(self.pc)                       # 表示用・対称性用（2 mm で間引いた全周モデル）
        mcfg = MaskSVDConfig(model_path=self.p.pipe_model)
        if self.p.masknet_dir:
            mcfg.masknet_dir = self.p.masknet_dir
        self.masknet = MaskSVD(mcfg, torch.device(self.device))
        self.cad_L, self.cad_A = cad_size(self.p.pipe_model)
        kw = self.p.kalman
        self.pipe_filter = None
        if self.p.pipe_kalman:
            S, _ = half_turn_symmetry(self.model, axis_index=1)   # 幹の軸まわりの 180° は同じ形
            self.pipe_filter = PoseFilterBank(**kw, symmetries=[S])
        self.sphere = None
        if self.p.enable_ball:
            self.ball_model = load_colored_model(self.p.ball_model, voxel=0.0005)
            self.sphere = SphereSeamRegistration(self.ball_model, feature="edge", edge_percent=0.10, device=self.device)
            syms = self.sphere.seam_symmetries()
            self.sphere.canonical_syms = [S[:3, :3] for S in syms]
            self.sphere.canonical_mode = "z_away"
            import open3d as o3d
            pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(self.ball_model[:, :3]))
            self.ball_xyz = np.asarray(pcd.voxel_down_sample(self.pc.voxel_size).points)   # 表示用
            self.ball_filter = None
            if self.p.ball_kalman:
                self.ball_filter = PoseFilterBank(**kw, symmetries=syms, canonical_ref=self.sphere.canonical_ref,
                                                  canonical_mode="z_away", switch_deg=self.p.sphere_switch_deg)

    def too_big(self, m, p, frame):
        """マスクが部品 1 個として大きすぎるか：見えている点の主軸方向の長さか実面積が，CAD の値の (1 + m) 倍を超える．"""
        if self.p.max_size_ratio <= 0:
            return False
        lim = 1.0 + self.p.max_size_ratio
        z = frame.depth[m].astype(np.float64) / 1000.0
        area = float(np.sum(z[z > 0] ** 2)) / (frame.K[0, 0] * frame.K[1, 1])
        if area > lim * self.cad_A:
            return True
        return principal_extent(p, 2.0)[0] > lim * self.cad_L[0]

    def model_points(self, kind):
        return self.ball_xyz if kind == "ball" else self.model

    def __call__(self, masks, ids, frame_raw: Frame, frame_refined: Frame = None, t=None):
        """masks：部品ごとのマスク，ids：部品の ID，frame_raw：生の深度（T字パイプ用），
        frame_refined：補完後の深度（ボール用．None なら生の深度）．同じ解像度・同じ内部パラメータ．PartPose のリストを返す．"""
        t = time.monotonic() if t is None else t
        frame_refined = frame_refined or frame_raw
        out, clouds, balls = [], {}, {}
        for i, (m, pid) in enumerate(zip(masks, ids)):
            p = mask_to_points(m, frame_raw, self.pc)
            if len(p) < self.pc.min_points:
                out.append(PartPose(pid, "pipe", None, "few_points"))
                continue
            if self.too_big(m, p, frame_raw):   # 部品 1 個より大きい（背景や部品の山全体など）
                out.append(PartPose(pid, "pipe", None, "too_big"))
                continue
            p = preprocess(p, self.pc)
            if self.sphere is not None and mask_circularity(m) >= self.p.circularity_min:
                balls[i] = mask_to_colored_points(m, frame_refined, self.pc, 0.0003)
                out.append(PartPose(pid, "ball", None))
                continue
            if enough_points(p, self.pc):
                clouds[i] = p
                out.append(PartPose(pid, "pipe", None))
            else:            # 一部しか見えていない（奥に隠れている）部品は推定しない
                out.append(PartPose(pid, "pipe", None, "few_points"))
        crops = {i: self.masknet.crop_model(p) for i, p in clouds.items()}
        for i, p in clouds.items():
            T = self.masknet.register(p, template=crops[i])
            if self.pipe_filter is not None:
                T, _ = self.pipe_filter.update(out[i].id, T, t)
            out[i].T = T
        for i, cp in balls.items():
            T = self.sphere(cp)
            if T is None:    # 縫い目が見えない（少ない）
                out[i].reason = "no_seam"
                continue
            if self.ball_filter is not None:
                T, _ = self.ball_filter.update(out[i].id, T, t)
            out[i].T = T
        return out
