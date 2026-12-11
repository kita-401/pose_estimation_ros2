"""部品 1 個の大きさ（大きすぎるマスクを除く判定に使う）．mask_reconstruction の cad_prior.py と同じ計算．
  L1 ≥ L2 ≥ L3 : PCA 軸に合わせた OBB の軸長
  A            : ランダムな回転で正射影したシルエット面積の最大値"""
from functools import lru_cache

import cv2
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def obb_lengths(p):
    c = p - p.mean(axis=0)
    _, _, Vt = np.linalg.svd(c, full_matrices=False)
    proj = c @ Vt.T
    return np.sort(np.ptp(proj, axis=0))[::-1]


def _spacing(p):
    d, _ = cKDTree(p).query(p, k=2)
    return float(np.median(d[:, 1]))


def max_projected_area(p, n_rot, seed):
    """ランダムな回転で xy 平面に正射影し，ラスタライズしたシルエットの面積の最大値 [m^2]．"""
    res = 2.0 * _spacing(p)
    c = p - p.mean(axis=0)
    best = 0.0
    k = np.ones((3, 3), np.uint8)
    for R in Rotation.random(n_rot, random_state=seed).as_matrix():
        q = (c @ R.T)[:, :2]
        ij = np.floor((q - q.min(axis=0)) / res).astype(int) + 1
        img = np.zeros(ij.max(axis=0) + 2, np.uint8)
        img[ij[:, 0], ij[:, 1]] = 1
        img = cv2.morphologyEx(img, cv2.MORPH_CLOSE, k)
        best = max(best, float(img.sum()) * res * res)
    return best


@lru_cache(maxsize=4)
def cad_size(path, n_rot=500, seed=0):
    """(L (3,) [m], A [m^2])．"""
    import open3d as o3d
    p = np.asarray(o3d.io.read_point_cloud(path).points)
    return tuple(obb_lengths(p)), max_projected_area(p, n_rot, seed)


def principal_extent(q, percentile):
    """点群の主成分軸方向の寸法（大きい順，[percentile, 100 - percentile] の幅）．"""
    c = q - q.mean(axis=0)
    _, _, Vt = np.linalg.svd(c, full_matrices=False)
    proj = c @ Vt.T
    return np.percentile(proj, 100 - percentile, axis=0) - np.percentile(proj, percentile, axis=0)
