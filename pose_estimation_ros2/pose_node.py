"""セグメントのラベル画像と深度から部品ごとの姿勢を求め，TF として配信するノード．

    python -m pose_estimation_ros2.pose_node --ros-args -p masknet_dir:=/path/to/MaskSVD

購読（同じ時刻印のものをそろえて使う）
  /segmentation/labels（16UC1．fragment_merge_seg_ros2 の seg_node．0 は背景，部品は ID + 1）
  /camera/color/image_raw（bgr8），/camera/color/camera_info，
  /camera/aligned_depth/image_raw（16UC1，mm．生の深度．T字パイプの点群に使う），
  /camera/refined_depth/image_raw（16UC1，mm．補完後の深度．ボールの点群に使う．lingbot_depth_ros2 の refine_node）
  カラー画像・深度はラベル画像の解像度（例 840×476）に縮小して使う（生の深度・補完後の深度は最近傍）
配信
  /tf                   : 部品ごとの姿勢 part_<ID>（camera_color_optical_frame → part_<ID>，モデル座標 → カメラ座標）．
                          最新の推定を 10 Hz で配信し続ける
  /pose/overlay         : 推定結果（マスクの輪郭・投影したモデル点・座標軸・ID）を重ねた画像（bgr8）
  /pose/model_points    : 推定姿勢に置いたモデル点群（PointCloud2，カメラ座標，部品ごとに色分け）
パラメータ：masknet_dir（空ならリポジトリの third_party/MaskSVD），enable_ball（true），pipe_kalman（true），
  ball_kalman（true），max_size_ratio（0.3），pipe_model・ball_model（空ならリポジトリの models/），device（空なら cuda があれば cuda）
"""
import array
import threading
import time

import cv2
import message_filters
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster

from pose_estimation_ros2.estimator import EstimatorParams, Frame, PoseEstimator
from pose_estimation_ros2.msg_utils import image_from_msg, image_msg
from pose_estimation_ros2.visualization import draw_poses, seg_color, transform


def points_msg(xyz, bgr, header):
    """点 (N, 3) [m] と色 (N, 3) BGR の点群メッセージ．"""
    c = bgr.astype(np.uint32)
    arr = np.zeros(len(xyz), dtype=[("x", "f4"), ("y", "f4"), ("z", "f4"), ("rgb", "u4")])
    arr["x"], arr["y"], arr["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    if len(c):
        arr["rgb"] = (c[:, 2] << 16) | (c[:, 1] << 8) | c[:, 0]
    m = PointCloud2()
    m.header = header
    m.height, m.width = 1, len(arr)
    m.fields = [PointField(name=n, offset=o, datatype=t, count=1)
                for n, o, t in (("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("rgb", 12, 6))]
    m.is_bigendian, m.point_step, m.row_step, m.is_dense = False, 16, 16 * len(arr), True
    m.data = array.array("B", arr.tobytes())
    return m


class PoseNode(Node):
    def __init__(self):
        super().__init__("pose_estimation")
        prm = {k: self.declare_parameter(k, v).value for k, v in dict(
            masknet_dir="", pipe_model="", ball_model="", enable_ball=True, pipe_kalman=True, ball_kalman=True,
            max_size_ratio=0.3, device="").items()}
        ep = EstimatorParams(masknet_dir=prm["masknet_dir"], enable_ball=prm["enable_ball"],
                             pipe_kalman=prm["pipe_kalman"], ball_kalman=prm["ball_kalman"],
                             max_size_ratio=prm["max_size_ratio"])
        if prm["pipe_model"]:
            ep.pipe_model = prm["pipe_model"]
        if prm["ball_model"]:
            ep.ball_model = prm["ball_model"]
        self.get_logger().info("姿勢推定のモデルを読み込み中（MaskNet・ボールのモデル）")
        self.est = PoseEstimator(ep, prm["device"] or None)
        self.tf = TransformBroadcaster(self)
        self.pub_ovl = self.create_publisher(Image, "/pose/overlay", 2)
        self.pub_pts = self.create_publisher(PointCloud2, "/pose/model_points", 2)
        subs = [message_filters.Subscriber(self, Image, "/segmentation/labels"),
                message_filters.Subscriber(self, Image, "/camera/color/image_raw"),
                message_filters.Subscriber(self, CameraInfo, "/camera/color/camera_info"),
                message_filters.Subscriber(self, Image, "/camera/aligned_depth/image_raw"),
                message_filters.Subscriber(self, Image, "/camera/refined_depth/image_raw")]
        # ラベル画像はカラー画像より 0.5〜1 秒遅れて届くので，カラー画像・深度を多めに待たせておく
        self.sync = message_filters.TimeSynchronizer(subs, 90)
        self.sync.registerCallback(self.on_frame)
        self.poses, self.frame_id = [], "camera_color_optical_frame"
        self.pose_lock = threading.Lock()
        self.create_timer(0.1, self.publish_tf)
        self.latest, self.stop = None, False
        self.cond = threading.Condition()
        self.n, self.t_sum = 0, 0.0
        self.thread = threading.Thread(target=self.worker, daemon=True)
        self.thread.start()
        self.get_logger().info(f"準備完了（デバイス {self.est.device}，ボール {'あり' if ep.enable_ball else 'なし'}）")

    def on_frame(self, labels, color, info, raw, refined):
        with self.cond:
            self.latest = (labels, color, info, raw, refined)
            self.cond.notify()

    def shutdown(self):
        with self.cond:
            self.stop = True
            self.cond.notify()
        self.thread.join(timeout=5.0)

    def publish_tf(self):
        stamp = self.get_clock().now().to_msg()
        with self.pose_lock:
            poses = list(self.poses)
        msgs = []
        for name, T in poses:
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, self.frame_id, name
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, T[:3, 3])
            q = Rotation.from_matrix(T[:3, :3]).as_quat()
            t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = map(float, q)
            msgs.append(t)
        if msgs:
            self.tf.sendTransform(msgs)

    def worker(self):
        while not self.stop:
            with self.cond:
                while self.latest is None and not self.stop:
                    self.cond.wait(0.5)
                frame, self.latest = self.latest, None
            if frame is None or self.stop:
                continue
            labels_m, color_m, info, raw_m, ref_m = frame
            t0 = time.perf_counter()
            lab = image_from_msg(labels_m)
            h, w = lab.shape
            bgr, raw, ref = image_from_msg(color_m), image_from_msg(raw_m), image_from_msg(ref_m)
            sx, sy = w / info.width, h / info.height
            k = info.k
            K = np.array([[k[0] * sx, 0, k[2] * sx], [0, k[4] * sy, k[5] * sy], [0, 0, 1]])
            rgb = cv2.resize(bgr, (w, h))
            if raw.shape != (h, w):
                raw = cv2.resize(raw, (w, h), interpolation=cv2.INTER_NEAREST)
            if ref.shape != (h, w):
                ref = cv2.resize(ref, (w, h), interpolation=cv2.INTER_NEAREST)
            vals = [int(v) for v in np.unique(lab) if v > 0]
            masks, ids = [lab == v for v in vals], [v - 1 for v in vals]
            parts = self.est(masks, ids, Frame(rgb, raw, K), Frame(rgb, ref, K))
            if self.stop:
                break
            self.frame_id = color_m.header.frame_id
            with self.pose_lock:
                self.poses = [(f"part_{p.id}", p.T) for p in parts if p.T is not None]
            self.publish_tf()
            hdr = Header(stamp=color_m.header.stamp, frame_id=self.frame_id)
            vis = [(p.id, m, p.T, self.est.model_points(p.kind)) for p, m in zip(parts, masks)]
            self.pub_ovl.publish(image_msg(draw_poses(rgb, K, vis), color_m.header.stamp, self.frame_id))
            xyz, col = [], []
            for p in parts:
                if p.T is None:
                    continue
                q = transform(self.est.model_points(p.kind)[::2], p.T)
                xyz.append(q)
                col.append(np.tile(np.array(seg_color(p.id), np.uint8), (len(q), 1)))
            self.pub_pts.publish(points_msg(np.vstack(xyz) if xyz else np.zeros((0, 3)),
                                            np.vstack(col) if col else np.zeros((0, 3), np.uint8), hdr))
            self.n += 1
            self.t_sum += time.perf_counter() - t0
            n_pose = sum(p.T is not None for p in parts)
            kinds = {kd: sum(p.kind == kd and p.T is not None for p in parts) for kd in ("pipe", "ball")}
            if self.n % 10 == 1:
                self.get_logger().info(f"{self.n} フレーム：マスク {len(parts)} 個，姿勢 {n_pose} 個（T字パイプ {kinds['pipe']}，"
                                       f"ボール {kinds['ball']}），平均 {1000 * self.t_sum / self.n:.0f} ms／フレーム")


def main(args=None):
    rclpy.init(args=args)
    node = PoseNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
