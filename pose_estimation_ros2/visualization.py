"""推定姿勢のモデル点群を画像に投影して可視化する（mask_reconstruction の pose_estimation/visualization.py から）．"""
import cv2
import numpy as np


def transform(points, T):
    return points @ T[:3, :3].T + T[:3, 3]


def seg_color(i):
    """部品 i の表示色（BGR）．色相を黄金比ずつ飛ばして選ぶので，番号が隣でも色が大きく変わる．"""
    hsv = np.uint8([[[int(180 * ((i * 0.6180339887) % 1.0)), 230, 255]]])
    return tuple(int(c) for c in cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)[0, 0])


def project(points, K):
    z = points[:, 2]
    u = K[0, 0] * points[:, 0] / z + K[0, 2]
    v = K[1, 1] * points[:, 1] / z + K[1, 2]
    return np.stack([u, v], axis=1), z


def draw_poses(bgr, K, parts, axis_len=0.03):
    """parts: [(ID, マスク, 姿勢 4x4 または None, モデル点 (N, 3))]．マスクの輪郭・投影したモデル点・座標軸を描く．
    姿勢のない部品は輪郭を灰色で描く．"""
    img = (bgr * 0.55).astype(np.uint8)
    for pid, mask, T, model in parts:
        col = seg_color(pid) if T is not None else (150, 150, 150)
        cnts, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(img, cnts, -1, col, 1)
        if T is None:
            continue
        uv, z = project(transform(model, T), K)
        ok = (z > 0) & (uv[:, 0] >= 0) & (uv[:, 0] < img.shape[1]) & (uv[:, 1] >= 0) & (uv[:, 1] < img.shape[0])
        for u, v in uv[ok].astype(int):
            cv2.circle(img, (u, v), 1, col, -1)
        pts = np.vstack([T[:3, 3]] + [T[:3, 3] + T[:3, k] * axis_len for k in range(3)])
        uv_ax, _ = project(pts, K)
        o = tuple(uv_ax[0].astype(int))
        for e, c in zip(uv_ax[1:], [(0, 0, 255), (0, 255, 0), (255, 0, 0)]):   # X: 赤, Y: 緑, Z: 青
            cv2.line(img, o, tuple(e.astype(int)), c, 2)
        cv2.putText(img, str(pid), o, cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2, cv2.LINE_AA)
    return img
