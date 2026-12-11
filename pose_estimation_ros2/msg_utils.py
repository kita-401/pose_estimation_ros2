"""sensor_msgs/Image と numpy の変換（cv_bridge を使わない．conda の Python でも動くように）．"""
import array

import numpy as np
from sensor_msgs.msg import Image
from std_msgs.msg import Header


def image_msg(img, stamp, frame_id):
    """bgr8（3 チャネル uint8）または 16UC1（uint16）の画像メッセージ．"""
    m = Image()
    m.header = Header(stamp=stamp, frame_id=frame_id)
    m.height, m.width = img.shape[:2]
    if img.dtype == np.uint16:
        m.encoding, m.step = "16UC1", img.shape[1] * 2
    else:
        m.encoding, m.step = "bgr8", img.shape[1] * 3
    m.data = array.array("B", np.ascontiguousarray(img).tobytes())   # bytes だと要素ごとの検査で遅い
    return m


def image_from_msg(m):
    """bgr8 / rgb8 / 16UC1 の画像メッセージ → numpy（カラーは BGR）．"""
    if m.encoding in ("16UC1", "mono16"):
        a = np.frombuffer(m.data, dtype=np.uint16)
        return a.reshape(m.height, m.step // 2)[:, :m.width]
    if m.encoding not in ("bgr8", "rgb8"):
        raise ValueError(f"対応していない画像の形式：{m.encoding}")
    a = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
    return a[..., ::-1] if m.encoding == "rgb8" else a
