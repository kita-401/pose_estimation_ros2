"""MaskNet でモデル点群を計測点群に対応する部分だけに削り，削ったモデルと計測点群の主成分で姿勢を求める（T字パイプ）．

mask_reconstruction の masksvd_exp/masksvd.py（MaskSVD）のうち，実機の既定の設定で使う部分：
  1. モデルを model_voxel で間引き，計測点群とともに重心で中心化し，モデルの半径で正規化して MaskNet に入れる
  2. MaskNet が選んだモデル点（計測点と対応する部分）を残す
  3. 削ったモデルと計測点群の主成分で回転の候補を作る（軸の符号 4 通り）
  4. 候補のうち fitness（対応距離 icp_threshold 以内の割合）が最も高いものを採用する（ICP はしない）
MaskNet のネットワーク定義（network.py）と重みは Iwaiy/MaskSVD のもの（scripts/fetch_masknet.sh で取得する）．
"""
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import open3d as o3d
import torch

DEFAULT_DIR = Path(__file__).resolve().parent.parent / "third_party" / "MaskSVD"
CHECKPOINT = "checkpoint/model_weight_epoch300_batchsize32_plane.pth"


@dataclass
class MaskSVDConfig:
    masknet_dir: str = str(DEFAULT_DIR)   # network.py と checkpoint/ のあるディレクトリ
    model_path: str = ""                  # モデル点群（単位 m）
    model_voxel: float = 0.0027           # [m] モデルの間引き
    icp_threshold: float = 0.01           # [m] 候補の fitness の対応距離


def load_masknet(masknet_dir, device):
    d = str(Path(masknet_dir).expanduser())
    if not (Path(d) / CHECKPOINT).exists():
        raise FileNotFoundError(f"MaskNet の重みがありません：{Path(d) / CHECKPOINT}（scripts/fetch_masknet.sh で取得してください）")
    if d not in sys.path:
        sys.path.insert(0, d)
    import network  # noqa: F401  （torch.load がクラス定義を参照する）
    obj = torch.load(str(Path(d) / CHECKPOINT), weights_only=False, map_location=device)
    if isinstance(obj, dict):                 # state_dict 形式の重み
        net = network.MaskNet()
        net.load_state_dict(obj)
    else:
        net = obj
    net.eval()
    return net.to(device)


def _pca_axes(p):
    c = p - p.mean(axis=0)
    _, _, Vt = np.linalg.svd(c, full_matrices=False)
    return Vt.T


class MaskSVD:
    def __init__(self, cfg: MaskSVDConfig, device=None):
        self.cfg = cfg
        self.device = device or torch.device("cuda" if torch.cuda.is_available() else "cpu")
        self.net = load_masknet(cfg.masknet_dir, self.device)
        self.model = o3d.io.read_point_cloud(cfg.model_path)
        mp = np.asarray(self.model.points)
        self.model_radius = float(np.max(np.linalg.norm(mp - mp.mean(axis=0), axis=1)))
        self.tmpl = np.asarray(self.model.voxel_down_sample(cfg.model_voxel).points)

    def crop_model(self, measured):
        """MaskNet で計測点群に対応するモデル点だけを残す（モデル座標のまま返す）．"""
        tmpl = self.tmpl
        rng = np.random.default_rng(0)
        src = measured
        if len(src) >= len(tmpl):
            # MaskNet（topk）は計測点の数だけモデル点を選ぶので，計測点をモデル点より少なくする
            src = measured[rng.choice(len(measured), len(tmpl) // 2, replace=False)]
        k = 1.0 / self.model_radius
        t_in, s_in = (tmpl - tmpl.mean(axis=0)) * k, (src - src.mean(axis=0)) * k
        tt = torch.tensor(t_in, dtype=torch.float32, device=self.device).unsqueeze(0)
        st = torch.tensor(s_in, dtype=torch.float32, device=self.device).unsqueeze(0)
        with torch.no_grad():
            self.net(tt, st)
        idx = self.net.mask_idx[0].cpu().numpy()
        return tmpl[idx] if len(idx) >= 10 else tmpl

    def register(self, measured, template=None):
        """モデル → カメラ の姿勢（4x4）．"""
        cfg = self.cfg
        if template is None:
            template = self.crop_model(measured)
        tm, sm = template.mean(axis=0), measured.mean(axis=0)
        Tv, Sv = _pca_axes(template), _pca_axes(measured)
        src = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(measured - sm))
        tgt = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(template - tm))
        inits = []
        for f in ([1, 1, 1], [-1, -1, 1], [-1, 1, -1], [1, -1, -1]):
            R = (Sv @ np.diag(f) @ Tv.T)
            if np.linalg.det(R) < 0:
                R = Sv @ np.diag(f) @ np.diag([-1, 1, 1]) @ Tv.T
            T0 = np.eye(4)
            T0[:3, :3] = R.T                  # 計測 → モデル
            inits.append(T0)
        fits = [o3d.pipelines.registration.evaluate_registration(src, tgt, cfg.icp_threshold, T0).fitness
                for T0 in inits]
        Tb = inits[int(np.argmax(fits))]
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = Tb[:3, :3], Tb[:3, 3] + tm - Tb[:3, :3] @ sm   # 計測 → モデル
        return np.linalg.inv(T)
