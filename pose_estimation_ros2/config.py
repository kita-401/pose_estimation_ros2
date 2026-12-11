"""姿勢推定のパラメータ（mask_reconstruction の pose_estimation/config.py の PoseConfig のうち，このノードで使うもの）．"""
from dataclasses import dataclass
from pathlib import Path


def model_dir():
    """モデル点群の場所：ソースのまま使うときはリポジトリの models/，colcon でインストールしたときは share/．"""
    src = Path(__file__).resolve().parent.parent / "models"
    if src.exists():
        return src
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory("pose_estimation_ros2")) / "models"
    except Exception:
        return src


MODEL_DIR = model_dir()


@dataclass
class PoseConfig:
    model_path: str = str(MODEL_DIR / "t_pipe_full.pcd")   # T字パイプの全周モデル（単位 m）
    # --- 計測点群の作成 ---
    depth_scale: float = 1000.0         # depth [uint16] / depth_scale = [m]
    depth_min: float = 0.1              # [m]
    depth_max: float = 2.0              # [m]
    mask_erode_px: int = 3              # マスク境界の飛び点を避けるため収縮させる
    min_points: int = 100               # これ未満のインスタンスは推定しない
    # ボクセルで間引いた後の計測点数が，同じボクセルで間引いた全周モデル（ratio_model_path）の点数の
    # この割合未満なら位置合わせしない（奥に隠れて一部しか見えていない部品を除く）
    min_model_ratio: float = 0.25
    ratio_model_path: str = str(MODEL_DIR / "t_pipe_full.pcd")
    outlier_nb: int = 20                # 統計的外れ値除去（0 で無効）
    outlier_std: float = 2.0
    voxel_size: float = 0.002           # [m] 計測点群・モデルの間引き
