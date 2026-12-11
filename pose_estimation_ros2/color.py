"""回転対称な物体（野球ボール）の判定と色付き点群（mask_reconstruction の pose_estimation/color_registration.py から）．"""
import cv2
import numpy as np
import open3d as o3d

# 回転対称な物体（ボール）とみなすマスクの円形度の下限．T字パイプ（10配置の正解マスク 146 個）は最大 0.81
# （0.70 以上はその 1 個だけ），実機の T字パイプは 0.67 以下．実機のボールは 0.80〜0.91
CIRCULARITY_MIN = 0.78


def mask_circularity(mask):
    """マスクの外形の円形度 4πA / P^2（円で 1，細長い・枝分かれした形ほど小さい）．"""
    cnts, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not cnts:
        return 0.0
    c = max(cnts, key=cv2.contourArea)
    per = cv2.arcLength(c, True)
    return float(4 * np.pi * cv2.contourArea(c) / per ** 2) if per > 0 else 0.0


def mask_to_colored_points(mask, frame, cfg, voxel):
    """マスク内の有効深度画素を色付き点群 (N, 6)（xyz [m]，RGB [0, 1]）にし，voxel で間引く．
    点の取り方は pointcloud.mask_to_points と同じ（マスクの収縮・深度の範囲）．frame.rgb は BGR．"""
    if cfg.mask_erode_px > 0:
        k = np.ones((2 * cfg.mask_erode_px + 1,) * 2, np.uint8)
        mask = cv2.erode(mask.astype(np.uint8), k) > 0
    v, u = np.nonzero(mask)
    z = frame.depth[v, u].astype(np.float64) / cfg.depth_scale
    ok = (z > cfg.depth_min) & (z < cfg.depth_max)
    u, v, z = u[ok], v[ok], z[ok]
    K = frame.K
    xyz = np.stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z], axis=1)
    rgb = frame.rgb[v, u][:, ::-1].astype(np.float64) / 255.0
    pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(xyz))
    pcd.colors = o3d.utility.Vector3dVector(rgb)
    pcd = pcd.voxel_down_sample(voxel)
    return np.hstack([np.asarray(pcd.points), np.asarray(pcd.colors)])


def load_colored_model(path, voxel):
    """色付きモデル点群 (N, 6) を voxel で間引いて読み込む．"""
    pcd = o3d.io.read_point_cloud(path).voxel_down_sample(voxel)
    return np.hstack([np.asarray(pcd.points), np.asarray(pcd.colors)])
